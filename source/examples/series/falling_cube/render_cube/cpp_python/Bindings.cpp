// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Python.h must precede headers that can include the C or C++ standard library.
// clang-format off
#include <Python.h>
// clang-format on

#include <isaacsim/client/prims/composites/GroundPlane.hpp>
#include <isaacsim/client/prims/lights/DistantLight.hpp>
#include <isaacsim/client/prims/physics/ColliderBody.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysxScene.hpp>
#include <isaacsim/client/prims/sensors/rendered/Sensors.hpp>
#include <isaacsim/client/prims/shapes/Cube.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/rendering/full/rtx/RtxConfig.hpp>
#include <isaacsim/sensors/outputs/OutputFrames.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/sensors/rendered/RenderProvider.hpp>
#include <isaacsim/simulation/Simulation.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <ios>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace prims = isaacsim::client::prims;
namespace manager = isaacsim::physics::manager;
namespace runtime = isaacsim::simulation;
namespace local = isaacsim::context::local;
namespace outputs = isaacsim::sensors::outputs;
namespace participant = isaacsim::sensors::participant;
namespace rendered = isaacsim::sensors::rendered;
using isaacsim::client::stage::Stage;

constexpr const char* g_kCameraPath = "/Environment/Camera";
constexpr const char* g_kLightPath = "/Environment/Light";
constexpr const char* g_kCapturePath = "/World/Capture";
constexpr const char* g_kCaptureAttribute = "step";
constexpr const char* g_kRenderProductPath = "/Render/Product";
constexpr const char* g_kRenderVarPath = "/Render/Product/LdrColor";
constexpr const char* g_kRenderVarName = "LdrColor";
constexpr const char* g_kCubePath = "/World/Cube";
constexpr interfaces::RationalRate g_kRate{ 60, 1 };
constexpr int g_kCaptureInterval = 15;
// Stop after the height stays nearly constant. The step budget bounds the run if it never settles.
constexpr int g_kMaxSimulationSteps = 300;
constexpr float g_kRestTravel = 1.0e-3f;
constexpr int g_kRestSteps = 3;

/**
 * @brief Throws when a stage or simulation operation fails.
 */
void checkResult(const interfaces::Result<void>& result, const char* context)
{
    if (!result)
    {
        throw std::runtime_error(std::string(context) + ": " + result.getError().message);
    }
}

/**
 * @brief Returns the value of a successful result, or throws its error.
 */
template <class T>
T checkResult(interfaces::Result<T> result, const char* context)
{
    if (!result)
    {
        throw std::runtime_error(std::string(context) + ": " + result.getError().message);
    }
    return std::move(result).getValue();
}

/**
 * @brief Runs the body of one activation, and reports an exception it throws as the failure that ends the run.
 */
template <class Body>
interfaces::Result<bool> runActivation(const char* participantName, Body&& body)
{
    try
    {
        return body();
    }
    catch (const std::exception& exception)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInternalError, std::string(participantName) + ": " + exception.what(), {} });
    }
}

/**
 * @brief Authors the simulated and rendered scene.
 */
void authorStage(const std::shared_ptr<local::LocalContext>& context)
{
    checkResult(context->create(), "Cannot create the stage");
    Stage stage(context);
    stage.definePrim("/World");
    stage.definePrim(g_kCapturePath);
    prims::composites::GroundPlane::define(context, "/World/Ground", array::Array(10.0f));
    auto cube = prims::shapes::Cube::define(context, g_kCubePath, array::Array(1.0f));
    cube.setLocalPoses(array::Array(std::vector<float>{ 0.0f, 0.0f, 2.0f }));

    auto physicsScene = prims::physics_scenes::PhysxScene::define(context, "/World/PhysicsScene");
    physicsScene.setEnabledGpuDynamics(array::Array(false));
    physicsScene.setBroadphaseTypes(std::string("MBP"));
    prims::physics::ColliderBody::apply(context, g_kCubePath);
    prims::physics::RigidBody::apply(context, g_kCubePath);

    auto light = prims::lights::DistantLight::define(context, g_kLightPath);
    light.setAngles(array::Array(1.0f));
    light.setIntensities(array::Array(4000.0f));
    light.setLocalPoses(std::nullopt, array::Array(std::vector<float>{ 0.4545f, 0.0801f, 0.1540f, 0.8733f }));

    auto sensor = prims::sensors::rendered::CameraSensor::define(
        context, g_kCameraPath, { g_kRenderProductPath }, "OmniSensorAPI", std::vector<std::string>{ g_kRenderVarName });
    // The camera samples at the physics rate, so every captured step is a sample time.
    sensor.setFrameRates(g_kRate);
    auto camera = sensor.getCameras();
    // Camera lengths use scene units; 2.4 authors the USD focalLength value 24.
    camera.setFocalLengths(array::Array(2.4));
    camera.setLocalPoses(array::Array(std::vector<double>{ 7.0, -7.0, 5.0 }),
                         array::Array(std::vector<double>{ 0.5166, 0.2140, 0.3171, 0.7658 }));

    sensor.getRenderProducts().setResolutions(array::Array(std::vector<int32_t>{ 480, 320 }));
}

/**
 * @brief Writes an RGBA image to a binary PPM file, dropping the alpha channel.
 */
void writePpm(const std::filesystem::path& path, const uint8_t* pixels, int64_t width, int64_t height)
{
    std::ofstream file(path, std::ios::binary);
    file << "P6\n" << width << " " << height << "\n255\n";
    for (int64_t pixel = 0; pixel < width * height; ++pixel)
    {
        file.write(reinterpret_cast<const char*>(pixels + pixel * 4), 3);
    }
    if (!file)
    {
        throw std::runtime_error("Cannot write the output file: " + path.string());
    }
}

/**
 * @brief Scene state at the end of a sampled rendering run.
 */
struct RenderResult
{
    float initialHeight = 0.0f; //!< Cube height before physics advances.
    float finalHeight = 0.0f; //!< Cube height after the last physics step.
    int steps = 0; //!< Number of completed physics steps.
    bool settled = false; //!< Whether the cube stopped moving within the step budget.
    std::vector<int> capturedSteps; //!< Physics steps whose frames were requested.
};

/**
 * @brief Follows the cube until it settles, and requests a frame at each sampled step.
 *
 * Physics runs first at each time and publishes the cube pose. A request is a write, which triggers the camera at the
 * same time, so each frame shows the state of the step that just completed. The camera cannot render time zero, where
 * no simulation time has elapsed, so the first frame is that of the first sampled step.
 */
class Control final : public interfaces::IViewParticipant
{
public:
    explicit Control(std::shared_ptr<local::LocalContext> context)
        : m_context(std::move(context)), m_cadence(checkResult(interfaces::Cadence::create(g_kRate), "Invalid rate"))
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> view) override
    {
        m_view = std::move(view);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_cadence.getNextTime();
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        return runActivation("control", [&]() -> interfaces::Result<bool> { return _execute(activation); });
    }

    interfaces::Result<void> close() override
    {
        m_cube.reset();
        m_view.reset();
        return {};
    }

    /** @brief Whether the cube settled or the step budget ran out. */
    bool done() const noexcept
    {
        return m_done.load(std::memory_order_acquire);
    }

    /** @brief The result of the run, complete once done() is true. */
    const RenderResult& result() const noexcept
    {
        return m_result;
    }

private:
    bool _execute(const interfaces::ParticipantActivation& activation)
    {
        checkResult(m_cadence.accept(activation.time), "Cannot schedule the control");
        if (!m_cube)
        {
            // Time zero reads the initial state, which physics publishes without integrating.
            m_cube.emplace(m_context, g_kCubePath);
            m_result.initialHeight = _cubeHeight();
            m_height = m_result.initialHeight;
            return false;
        }
        if (done())
        {
            return false;
        }
        ++m_result.steps;
        const float previousHeight = m_height;
        m_height = _cubeHeight();
        m_restingSteps = std::abs(m_height - previousHeight) < g_kRestTravel ? m_restingSteps + 1 : 0;
        const bool finished = m_restingSteps >= g_kRestSteps || m_result.steps >= g_kMaxSimulationSteps;
        // Save the final pose even when the last step is between scheduled captures.
        if (m_result.steps % g_kCaptureInterval == 0 || finished)
        {
            const array::Array step(std::vector<int64_t>{ m_result.steps });
            checkResult(m_view->write(interfaces::Query(g_kCapturePath), g_kCaptureAttribute, interfaces::Values(step)),
                        "Cannot request a frame");
            m_result.capturedSteps.push_back(m_result.steps);
        }
        if (finished)
        {
            m_result.finalHeight = m_height;
            m_result.settled = m_restingSteps >= g_kRestSteps;
            m_done.store(true, std::memory_order_release);
        }
        return true;
    }

    float _cubeHeight()
    {
        const array::Array positions = std::get<0>(m_cube->getWorldPoses());
        return static_cast<const float*>(positions.data())[2];
    }

    std::shared_ptr<local::LocalContext> m_context;
    std::shared_ptr<interfaces::ISimulationView> m_view;
    interfaces::Cadence m_cadence;
    std::optional<prims::physics::RigidBody> m_cube;
    RenderResult m_result;
    float m_height = 0.0f;
    int m_restingSteps = 0;
    std::atomic<bool> m_done{ false };
};

/**
 * @brief Saves each frame the camera publishes, named by the step that requested it.
 */
class Save final : public interfaces::IViewParticipant
{
public:
    explicit Save(std::filesystem::path outputDirectory) : m_outputDirectory(std::move(outputDirectory))
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> view) override
    {
        m_view = std::move(view);
        return {};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        // The host never queries a reactive attachment's schedule.
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eNotSupported, "The save participant activates only when the camera publishes", {} });
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        return runActivation("save", [&]() -> interfaces::Result<bool> { return _execute(activation); });
    }

    interfaces::Result<void> close() override
    {
        m_view.reset();
        return {};
    }

    /** @brief Steps whose frames were saved, in order. Read it once the simulation has closed. */
    const std::vector<int>& saved() const noexcept
    {
        return m_saved;
    }

private:
    bool _execute(const interfaces::ParticipantActivation& activation)
    {
        // Reactive participants start at time zero, before any frame is requested.
        if (activation.time == 0)
        {
            return false;
        }
        const interfaces::Values request = checkResult(
            m_view->read(interfaces::Query(g_kCapturePath), g_kCaptureAttribute), "Cannot read the frame request");
        const int step = static_cast<int>(std::get<array::Array>(request.getStorage()).item<int64_t>());

        // One read takes the frame's validity, time and pixels from the same state.
        const outputs::OutputFrames frames = checkResult(
            outputs::readOutputFrames(*m_view, interfaces::Query(g_kRenderVarPath)), "Cannot read the color frame");
        const outputs::OutputFrame& frame = frames.frames.at(0);
        if (!frame.valid())
        {
            throw std::runtime_error("Rendering failed: the color frame is not valid.");
        }
        if (frame.endTime != activation.time)
        {
            throw std::runtime_error("Expected a frame at " + std::to_string(activation.time) +
                                     " ns, received one at " + std::to_string(frame.endTime) + " ns.");
        }
        const array::Array* values = frame.field();
        if (values == nullptr)
        {
            throw std::runtime_error("The color frame has no pixels.");
        }
        const array::Array pixels = values->toDevice(array::Device::Cpu()).contiguous();
        if (pixels.dtype() != array::Dtype::UInt8() || pixels.ndim() != 3 || pixels.shape()[2] != 4)
        {
            throw std::runtime_error("The color frame is not an RGBA8 image.");
        }
        char name[64];
        std::snprintf(name, sizeof(name), "frame_%04d.ppm", step);
        writePpm(
            m_outputDirectory / name, static_cast<const uint8_t*>(pixels.data()), pixels.shape()[1], pixels.shape()[0]);
        m_saved.push_back(step);
        return false;
    }

    std::filesystem::path m_outputDirectory;
    std::shared_ptr<interfaces::ISimulationView> m_view;
    std::vector<int> m_saved;
};

/**
 * @brief Owns the simulation and the stage it runs on.
 *
 * The stage owns the OVStage instance that physics and the camera's renderer share, so it must outlive the
 * simulation. The teardown order is expressed here rather than left to process shutdown.
 */
class Workflow
{
public:
    ~Workflow()
    {
        if (m_simulation != nullptr)
        {
            // Closing stops execution and closes the participants: the camera releases its renderer, and physics
            // detaches the engine.
            static_cast<void>(m_simulation->close());
        }
        if (m_context != nullptr && m_context->getStageId() != -1)
        {
            static_cast<void>(m_context->close());
        }
    }

    Workflow() = default;
    Workflow(const Workflow&) = delete;
    Workflow& operator=(const Workflow&) = delete;

    /**
     * @brief Simulates the falling cube and saves sampled frames.
     * @param[in] outputDirectory Directory for the captured PPM files.
     * @param[in] rendererLibrary Absolute path of the OVRTX renderer library.
     * @return Initial height, final height, completed steps, whether the cube stopped moving, and the saved steps.
     */
    RenderResult run(const std::filesystem::path& outputDirectory, const std::string& rendererLibrary)
    {
        m_context = local::makeLocalContext();
        authorStage(m_context);

        // The physics engine and the camera's renderer share the OVStage stage that finalize() moves the scene to:
        // the engine reads the scene it simulates from the stage, and publishes the poses the renderer reads.
        checkResult(m_context->finalize(), "Cannot move the stage to OVStage");

        // The sensor participant finds the camera's render product on the stage, renders it through a renderer of its
        // own, with the OVRTX library, and publishes the image as the camera's LdrColor sensor output.
        participant::SensorParticipant::Providers providers;
        providers.emplace(
            isaacsim::rendering::full::rtx::g_kRendererId,
            checkResult(rendered::makeRenderProvider(rendererLibrary), "Cannot create the render provider"));
        auto camera = checkResult(
            participant::SensorParticipant::create(m_context, g_kRate, "render_cube.camera", std::move(providers)),
            "Cannot create the camera");

        // The first render compiles the renderer's shaders inside an activation, which takes minutes against a cold
        // cache, so both startup and activations get the longer limit.
        m_simulation = std::make_shared<runtime::Simulation>(
            m_context->getStageId(), std::chrono::minutes(7), std::chrono::minutes(7));
        checkResult(m_simulation->create(), "Cannot create the simulation");
        manager::PhysicsConfig physicsConfig;
        physicsConfig.rate = g_kRate;
        auto control = std::make_shared<Control>(m_context);
        auto save = std::make_shared<Save>(outputDirectory);
        checkResult(m_simulation->attachParticipant(
                        "physics", checkResult(manager::makePhysics(physicsConfig), "Cannot create physics"), 1),
                    "Cannot attach physics");
        checkResult(m_simulation->attachParticipant("control", control, 2), "Cannot attach the control");
        // Only the control's requests write, so the camera renders the sampled steps alone.
        checkResult(
            m_simulation->attachParticipant("camera", camera, 3, true, { "control" }), "Cannot attach the camera");
        checkResult(m_simulation->attachParticipant("save", save, 4, true, { "camera" }), "Cannot attach the saver");

        // Each step ends just past one physics time, so every participant at that time has run when it returns. The
        // first step, of one nanosecond, runs time zero.
        const auto period = checkResult(interfaces::Period::create(g_kRate), "Invalid rate");
        for (uint64_t frame = 0; !control->done(); ++frame)
        {
            const interfaces::Timestamp interval = frame == 0 ?
                                                       1 :
                                                       checkResult(period.getTimeAt(frame), "Invalid time") -
                                                           checkResult(period.getTimeAt(frame - 1), "Invalid time");
            checkResult(m_simulation->step(interfaces::Duration(interval)), "The simulation failed");
        }
        // Closing joins the participants' workers, so their results can be read afterwards.
        checkResult(m_simulation->close(), "Cannot close the simulation");
        m_simulation.reset();

        RenderResult result = control->result();
        if (save->saved() != result.capturedSteps)
        {
            throw std::runtime_error("The saved frames are not the requested ones.");
        }
        std::printf("Cube height: %.3f -> %.3f over %d steps.\n", result.initialHeight, result.finalHeight, result.steps);
        std::printf("Rendered %zu frames to %s.\n", save->saved().size(), outputDirectory.string().c_str());
        std::fflush(stdout);
        return result;
    }

private:
    std::shared_ptr<local::LocalContext> m_context;
    std::shared_ptr<runtime::Simulation> m_simulation;
};

PyObject* renderCube(PyObject*, PyObject* args)
{
    const char* outputDirectory = nullptr;
    const char* rendererLibrary = nullptr;
    if (PyArg_ParseTuple(args, "ss", &outputDirectory, &rendererLibrary) == 0)
    {
        return nullptr;
    }
    std::optional<std::string> error;
    RenderResult result;
    // The simulation runs its participants on its own workers, so the GIL is released while it runs.
    Py_BEGIN_ALLOW_THREADS;
    try
    {
        Workflow workflow;
        result = workflow.run(std::filesystem::path(outputDirectory), rendererLibrary);
    }
    catch (const std::exception& exception)
    {
        error = exception.what();
    }
    catch (...)
    {
        error = "The Isaac Sim C++ API reported an unknown error.";
    }
    Py_END_ALLOW_THREADS;
    if (error.has_value())
    {
        PyErr_SetString(PyExc_RuntimeError, error->c_str());
        return nullptr;
    }
    PyObject* capturedSteps = PyTuple_New(static_cast<Py_ssize_t>(result.capturedSteps.size()));
    if (capturedSteps == nullptr)
    {
        return nullptr;
    }
    for (size_t index = 0; index < result.capturedSteps.size(); ++index)
    {
        PyObject* step = PyLong_FromLong(result.capturedSteps[index]);
        if (step == nullptr)
        {
            Py_DECREF(capturedSteps);
            return nullptr;
        }
        PyTuple_SET_ITEM(capturedSteps, static_cast<Py_ssize_t>(index), step);
    }
    // N passes the reference to the tuple of captured steps to the result.
    return Py_BuildValue("(ddiON)", result.initialHeight, result.finalHeight, result.steps,
                         result.settled ? Py_True : Py_False, capturedSteps);
}

PyMethodDef g_methods[] = {
    { "render_cube", renderCube, METH_VARARGS,
      "Save sampled frames and return initial height, final height, completed steps, settled state, and saved steps." },
    { nullptr, nullptr, 0, nullptr },
};

PyModuleDef g_module = {
    PyModuleDef_HEAD_INIT,
    "_render_cube_cpp",
    "C++ with Python Isaac Sim falling cube rendering example.",
    -1,
    g_methods,
};

} // namespace

PyMODINIT_FUNC PyInit__render_cube_cpp()
{
    return PyModule_Create(&g_module);
}
