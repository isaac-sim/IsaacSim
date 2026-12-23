// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/presentation/Export.h>

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
/** @brief Deployment relationship established by the authenticated host, never a client locality claim. */
enum class Deployment
{
    /** @brief The consumer runs in the producer's process. */
    eInProcess,
    /** @brief The consumer runs in another process on the same machine. */
    eLocal,
    /** @brief The consumer runs on another machine. */
    eRemote
};
/** @brief One installed, usable route. Transport and codec selection are independent of renderer choice. */
struct PresentationOffer
{
    /** @brief Transport identifier. */
    std::string transport;
    /** @brief Codec identifier, or none for unencoded data. */
    std::string codec;
    /** @brief Compatible memory domain. */
    std::string memory = "cpu";
    /** @brief Whether image values are preserved exactly. */
    bool lossless = true;
    /** @brief Whether alpha is preserved. */
    bool alpha = true;
};
/** @brief Required transport, codec, and fidelity; explicit requirements never silently degrade. */
struct PresentationRequest
{
    /** @brief Requested transport, or auto. */
    std::string transport = "auto";
    /** @brief Requested codec, or auto. */
    std::string codec = "auto";
    /** @brief Require exact image values. */
    bool lossless = false;
    /** @brief Require alpha. */
    bool alpha = false;
};
/**
 * @brief Select an index into producer offers, or throw invalid_argument when no route satisfies the request.
 * @details
 * An offer qualifies when its transport is allowed for the deployment, an identical offer appears in @p consumer,
 * and it satisfies every explicit requirement in @p request. Among qualifying offers, the earliest transport in the
 * deployment's preference order wins, then the earliest codec in the order none, h264, av1, jpeg, png, with any other
 * codec last; the first offer wins a tie. In-process deployments allow direct_gpu, direct, shared_gpu, shared_cpu,
 * webrtc and http; local deployments allow shared_gpu, shared_cpu, webrtc and http; remote deployments allow webrtc
 * and http.
 *
 * @param[in] offers Routes the producer supports.
 * @param[in] consumer Routes the consumer supports.
 * @param[in] deployment Relationship between producer and consumer.
 * @param[in] request Required transport, codec and fidelity.
 * @return Index of the selected offer in @p offers.
 * @throws std::invalid_argument If @p deployment is not a Deployment enumerator or no offer qualifies.
 */
ISAACSIM_VIEWPORTS_PRESENTATION_API size_t negotiate(const std::vector<PresentationOffer>& offers,
                                                     const std::vector<PresentationOffer>& consumer,
                                                     Deployment deployment,
                                                     const PresentationRequest& request = {});

/** @brief Transport resources for one authorized presentation consumer. */
class ISAACSIM_VIEWPORTS_PRESENTATION_API PresentationSession
{
public:
    virtual ~PresentationSession() = default;
    /** @brief Release session resources and stop further delivery. */
    virtual void close() = 0;
};
/** @brief Registry of installed providers; only the selected factory initializes resources. */
class ISAACSIM_VIEWPORTS_PRESENTATION_API PresentationRegistry
{
public:
    /** @brief Create a session with host-supplied, provider-specific options. */
    using Factory = std::function<std::shared_ptr<PresentationSession>(const manager::Metadata&)>;
    /**
     * @brief Register a unique supported route at configuration time.
     * @param[in] offer Route the provider supports.
     * @param[in] factory Callback that creates a session for the route.
     * @throws std::invalid_argument If @p factory is empty or an identical offer is already registered.
     */
    void registerProvider(PresentationOffer offer, Factory factory);
    /** @brief Return advertised routes in registration order. */
    std::vector<PresentationOffer> getOffers() const;
    /**
     * @brief Negotiate and open a session after the caller has authorized its consumer.
     * @param[in] consumer Routes the consumer supports.
     * @param[in] deployment Relationship between producer and consumer.
     * @param[in] request Required transport, codec and fidelity.
     * @param[in] options Provider-specific options passed to the selected factory.
     * @return Selected offer and the session its factory created.
     * @throws std::invalid_argument If negotiate() finds no qualifying offer.
     * @throws std::runtime_error If the factory returns no session.
     * @note Exceptions from the factory propagate unchanged.
     */
    std::pair<PresentationOffer, std::shared_ptr<PresentationSession>> open(
        const std::vector<PresentationOffer>& consumer,
        Deployment deployment,
        const PresentationRequest& request = {},
        const manager::Metadata& options = manager::Metadata::object()) const;

private:
    std::vector<std::pair<PresentationOffer, Factory>> m_providers;
};
}
}
}
