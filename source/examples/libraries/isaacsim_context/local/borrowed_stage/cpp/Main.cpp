// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>

#include <exception>
#include <iostream>
#include <string>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local;
namespace usd = isaacsim::context::usd;

namespace
{

const std::string g_kScene = R"usda(#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Xform "World" {
    def Cube "Cube" {
    }
}
)usda";
const std::vector<std::string> g_kPrims{ "/World/Cube", "/World/Sphere" };

std::string readPrimTypes(const interfaces::IData& data)
{
    const auto values = data.read(g_kPrims, "usd-prim-type").getValue();
    std::string types;
    for (const auto& type : std::get<interfaces::Values::StringList>(values.getStorage()))
    {
        types += (types.empty() ? "" : ", ") + type;
    }
    return "[" + types + "]";
}

void run()
{
    // An editor opens an OpenUSD stage and keeps owning it.
    auto editor = usd::makeUsdContext(usd::Backend::eOpenUsd);
    editor->create(interfaces::SerializedUsd{ g_kScene }).getValue();

    // A borrowed OpenUSD stage starts the authoring phase; the context authors the editor's stage in place.
    auto context = local::makeLocalContext(editor->getStageId(), usd::Backend::eOpenUsd).getValue();
    context->definePrim(std::vector<std::string>{ "/World/Sphere" }, "Sphere").getValue();
    std::cout << "editor reads " << readPrimTypes(*editor) << " while the context authors\n";

    // finalize() loads the authored stage into an OVStage stage that the context owns,
    // and detaches the editor's stage instead of closing it.
    context->finalize().getValue();
    std::cout << "context simulating=" << std::boolalpha << context->isSimulating()
              << ", own stage=" << (context->getStagePointer() != editor->getStagePointer()) << ", reads "
              << readPrimTypes(*context) << '\n';
    context->close().getValue();
    std::cout << "editor still reads " << readPrimTypes(*editor) << '\n';

    // A runtime that already simulates an OVStage stage shares it; a borrowed OVStage stage starts simulating.
    auto runtime = usd::makeUsdContext(usd::Backend::eOvStage);
    runtime->create(interfaces::SerializedUsd{ g_kScene }).getValue();
    context = local::makeLocalContext(runtime->getStageId(), usd::Backend::eOvStage).getValue();
    std::cout << "shared stage simulating=" << context->isSimulating()
              << ", same stage=" << (context->getStageId() == runtime->getStageId()) << '\n';
    context->definePrim(std::vector<std::string>{ "/World/Sphere" }, "Sphere").getValue();
    // Releasing the context only detaches the borrowed stage; the runtime keeps it open and sees the context's changes.
    context.reset();
    std::cout << "runtime still reads " << readPrimTypes(*runtime) << '\n';

    runtime->close().getValue();
    editor->close().getValue();
}

} // namespace

int main()
{
    try
    {
        run();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Borrowed stage example failed: " << error.what() << '\n';
        return 1;
    }
}
