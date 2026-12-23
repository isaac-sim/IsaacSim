// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/presentation/Presentation.hpp"

#include <isaacsim/viewports/manager/Frame.hpp>

#include <algorithm>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
namespace
{
bool equal(const PresentationOffer& a, const PresentationOffer& b)
{
    return std::tie(a.transport, a.codec, a.memory, a.lossless, a.alpha) ==
           std::tie(b.transport, b.codec, b.memory, b.lossless, b.alpha);
}
std::string flag(bool value)
{
    return value ? "true" : "false";
}
std::string describe(const PresentationOffer& offer)
{
    return "(transport=" + offer.transport + ", codec=" + offer.codec + ", memory=" + offer.memory +
           ", lossless=" + flag(offer.lossless) + ", alpha=" + flag(offer.alpha) + ")";
}
}
size_t negotiate(const std::vector<PresentationOffer>& offers,
                 const std::vector<PresentationOffer>& consumer,
                 Deployment deployment,
                 const PresentationRequest& request)
{
    std::vector<std::string> transports;
    switch (deployment)
    {
    case Deployment::eInProcess:
        transports = { "direct_gpu", "direct", "shared_gpu", "shared_cpu", "webrtc", "http" };
        break;
    case Deployment::eLocal:
        transports = { "shared_gpu", "shared_cpu", "webrtc", "http" };
        break;
    case Deployment::eRemote:
        transports = { "webrtc", "http" };
        break;
    default:
        throw std::invalid_argument("Unknown deployment relationship: " + std::to_string(static_cast<int>(deployment)));
    }
    const std::vector<std::string> codecs{ "none", "h264", "av1", "jpeg", "png" };
    size_t selected = offers.size();
    std::pair<size_t, size_t> best{ transports.size(), codecs.size() };
    for (size_t index = 0; index < offers.size(); ++index)
    {
        const auto& offer = offers[index];
        auto transport = std::find(transports.begin(), transports.end(), offer.transport);
        if (transport == transports.end() ||
            !std::any_of(consumer.begin(), consumer.end(), [&](const auto& item) { return equal(offer, item); }) ||
            (request.transport != "auto" && request.transport != offer.transport) ||
            (request.codec != "auto" && request.codec != offer.codec) || (request.lossless && !offer.lossless) ||
            (request.alpha && !offer.alpha))
        {
            continue;
        }
        std::pair<size_t, size_t> rank{ transport - transports.begin(),
                                        std::find(codecs.begin(), codecs.end(), offer.codec) - codecs.begin() };
        if (rank < best)
        {
            best = rank;
            selected = index;
        }
    }
    if (selected == offers.size())
    {
        throw std::invalid_argument("No compatible presentation offer satisfies the deployment and request (transport=" +
                                    request.transport + ", codec=" + request.codec +
                                    ", lossless=" + flag(request.lossless) + ", alpha=" + flag(request.alpha) + ")");
    }
    return selected;
}
void PresentationRegistry::registerProvider(PresentationOffer offer, Factory factory)
{
    if (!factory)
    {
        throw std::invalid_argument("A presentation provider requires a factory, none given for offer " + describe(offer));
    }
    if (std::any_of(
            m_providers.begin(), m_providers.end(), [&](const auto& provider) { return equal(provider.first, offer); }))
    {
        throw std::invalid_argument("A presentation provider is already registered for offer " + describe(offer));
    }
    m_providers.emplace_back(std::move(offer), std::move(factory));
}
std::vector<PresentationOffer> PresentationRegistry::getOffers() const
{
    std::vector<PresentationOffer> result;
    result.reserve(m_providers.size());
    for (const auto& provider : m_providers)
    {
        result.push_back(provider.first);
    }
    return result;
}
std::pair<PresentationOffer, std::shared_ptr<PresentationSession>> PresentationRegistry::open(
    const std::vector<PresentationOffer>& consumer,
    Deployment deployment,
    const PresentationRequest& request,
    const manager::Metadata& options) const
{
    const auto& provider = m_providers.at(negotiate(getOffers(), consumer, deployment, request));
    auto session = provider.second(options);
    if (!session)
    {
        throw std::runtime_error("The presentation provider for offer " + describe(provider.first) +
                                 " returned no session");
    }
    return { provider.first, std::move(session) };
}
}
}
}
