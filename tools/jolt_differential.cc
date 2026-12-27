// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The Jolt differential: the same scenes built in Maul3D and in Jolt
// Physics at the commit CMakeLists.txt pins, stepped at the same rate,
// timed and counted. Each engine runs at its own default solver
// settings: Maul3D at four substeps a step, Jolt at one collision step
// with its ten velocity and two position iterations. Both use the same
// shapes, sizes, densities, friction and gravity. With workers each
// runs on its own kind of pool: Jolt on its JobSystemThreadPool, and
// Maul3D, which hands its host two tasks a step through its task hooks,
// on a pool of spinning workers (SpinPool below).
//
//   jolt_differential [threads] [repeats] [scene] [steps]
//
// threads is how many threads step a world: 1 runs Maul3D serially and
// Jolt's pool with no workers, so each step runs on the calling thread
// alone; N gives each engine N - 1 workers beside the calling thread. Each scene runs `repeats`
// times on each side and reports its best run. On Linux each run also counts the user instructions
// the calling thread retires in the timed part, from the kernel's counter, which the machine's load
// does not change; with workers the count misses the workers' share, so only the single-threaded
// count is a measure of work. The third argument runs one scene alone: stack, ragdolls, sleep,
// vehicles or queries; a fourth sets the steps the stepped scenes run, for a short profile.
// With M3_POOL=jolt in the environment, Maul3D's tasks run on a JobSystemThreadPool like Jolt's
// instead (JoltHooks below), each task cut into as many jobs as the pool has threads.
//
// The scenes:
//   stack     Jolt's own PyramidScene: 1,240 boxes of 2 m in a pyramid
//             15 high on a static box, never sleeping, 300 steps.
//   ragdolls  160 ragdolls of 10 bodies and 9 joints (a cone socket
//             for the neck, shoulders and hips, a limited hinge for the
//             elbows and knees) falling in a heap, 600 steps.
//   sleep     10,000 boxes of three sizes dropped in short towers onto
//             a floor, settling to sleep, 900 steps.
//   vehicles  100 four-wheeled raycast cars with an engine, a gearbox
//             and a differential, driving in circles, 600 steps.
//   queries   the sleep scene once it has settled: 20,000 closest-hit
//             rays and 20,000 closest-hit sphere casts straight down.

#include <maul3d/maul3d.h>

// Jolt.h comes before every other Jolt header.
// clang-format off
#include <Jolt/Jolt.h>
// clang-format on

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/RegisterTypes.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <linux/perf_event.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace
{

constexpr float kStep = 1.0f / 60.0f;
constexpr int kSubsteps = 4;
constexpr float kDensity = 1000.0f;
constexpr float kFriction = 0.6f;
constexpr float kGravity = -9.81f;

// --- Measuring ---------------------------------------------------------------

// The calling thread's user instructions, from the kernel's counter;
// -1 where there is none.
class InstructionCounter
{
  public:
    InstructionCounter()
    {
#if defined(__linux__)
        perf_event_attr attr;
        std::memset(&attr, 0, sizeof(attr));
        attr.type = PERF_TYPE_HARDWARE;
        attr.size = sizeof(attr);
        attr.config = PERF_COUNT_HW_INSTRUCTIONS;
        attr.disabled = 1;
        attr.exclude_kernel = 1;
        attr.exclude_hv = 1;
        fd_ = (int)syscall(SYS_perf_event_open, &attr, 0, -1, -1, 0);
#endif
    }
    ~InstructionCounter()
    {
#if defined(__linux__)
        if (fd_ >= 0)
        {
            close(fd_);
        }
#endif
    }
    InstructionCounter(const InstructionCounter&) = delete;
    InstructionCounter& operator=(const InstructionCounter&) = delete;

    void Start()
    {
#if defined(__linux__)
        if (fd_ >= 0)
        {
            ioctl(fd_, PERF_EVENT_IOC_RESET, 0);
            ioctl(fd_, PERF_EVENT_IOC_ENABLE, 0);
        }
#endif
    }
    int64_t Stop()
    {
#if defined(__linux__)
        if (fd_ >= 0)
        {
            ioctl(fd_, PERF_EVENT_IOC_DISABLE, 0);
            long long count = 0;
            if (read(fd_, &count, sizeof(count)) == (ssize_t)sizeof(count))
            {
                return count;
            }
        }
#endif
        return -1;
    }

  private:
    int fd_ = -1;
};

// One timed part: its wall time, its instructions and the work it did.
struct Measure
{
    double ms = 0.0;
    int64_t instructions = -1;
    int64_t units = 0;  // steps, rays or casts
    int64_t awake = 0;  // awake dynamic bodies at the end
    double check = 0.0; // a scene-specific sanity value, printed
};

class Timer
{
  public:
    void Start()
    {
        counter_.Start();
        t0_ = std::chrono::steady_clock::now();
    }
    void Stop(Measure* m)
    {
        auto t1 = std::chrono::steady_clock::now();
        m->instructions = counter_.Stop();
        m->ms = std::chrono::duration<double, std::milli>(t1 - t0_).count();
    }

  private:
    InstructionCounter counter_;
    std::chrono::steady_clock::time_point t0_;
};

// --- Scene descriptions, shared by both sides --------------------------------

enum class Kind
{
    box,
    sphere,
    capsule
};

struct Piece
{
    Kind kind;
    double x, y, z;
    float a, b; // box: half extent a on every axis; sphere: radius a;
                // capsule: half height a along y, radius b
};

uint64_t SplitMix(uint64_t* state)
{
    uint64_t z = (*state += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

double Uniform(uint64_t* state, double lo, double hi)
{
    return lo + (hi - lo) * (double)(SplitMix(state) >> 11) * (1.0 / 9007199254740992.0);
}

// Jolt's PyramidScene: 15 layers of 2 m boxes, each layer one box
// narrower on each side, offset by half a box on the odd layers.
std::vector<Piece> StackPieces()
{
    std::vector<Piece> out;
    const int height = 15;
    for (int i = 0; i < height; ++i)
    {
        for (int j = i / 2; j < height - (i + 1) / 2; ++j)
        {
            for (int k = i / 2; k < height - (i + 1) / 2; ++k)
            {
                double shift = (i & 1) != 0 ? 1.0 : 0.0;
                out.push_back({Kind::box, -height + 2.0 * j + shift, 1.0 + 2.5 * i,
                               -height + 2.0 * k + shift, 1.0f, 0.0f});
            }
        }
    }
    return out;
}

// 10,000 boxes of three sizes over a 50 by 50 grid 2 m apart, four
// layers high, each nudged a little: they land in short towers and
// settle to sleep.
std::vector<Piece> RainPieces()
{
    std::vector<Piece> out;
    uint64_t rng = 0x5EEDull;
    const float sizes[3] = {0.3f, 0.4f, 0.5f};
    for (int layer = 0; layer < 4; ++layer)
    {
        for (int i = 0; i < 50; ++i)
        {
            for (int j = 0; j < 50; ++j)
            {
                double x = -49.0 + 2.0 * i + Uniform(&rng, -0.1, 0.1);
                double z = -49.0 + 2.0 * j + Uniform(&rng, -0.1, 0.1);
                double y = 1.0 + 1.5 * layer;
                out.push_back({Kind::box, x, y, z, sizes[(layer + i + j) % 3], 0.0f});
            }
        }
    }
    return out;
}

// A ragdoll's parts, relative to its pelvis, as bench/scenes.c's.
struct Part
{
    Kind kind;
    double x, y;
    float a, b;
};

struct Socket
{
    int a, b;           // part indices
    float ax, ay;       // anchor on a, in a's frame
    float bx, by;       // anchor on b, in b's frame
    float cone;         // a cone socket's angle; < 0 for a hinge
    float lower, upper; // a hinge's limits about x
};

struct Doll
{
    std::vector<Part> parts;
    std::vector<Socket> joints;
};

Doll MakeDoll()
{
    Doll d;
    d.parts.push_back({Kind::box, 0.0, 0.3, 0.2f, 0.3f}); // torso: half 0.2 x 0.3 x 0.12
    d.parts.push_back({Kind::sphere, 0.0, 0.8, 0.12f, 0.0f});
    d.joints.push_back({0, 1, 0.0f, 0.35f, 0.0f, -0.15f, 0.5f, 0.0f, 0.0f});
    for (int side = 0; side < 2; ++side)
    {
        float s = side == 0 ? -1.0f : 1.0f;
        for (int leg = 0; leg < 2; ++leg)
        {
            float rootX = leg == 0 ? 0.28f * s : 0.1f * s;
            float rootY = leg == 0 ? 0.25f : -0.3f;
            int upper = (int)d.parts.size();
            d.parts.push_back({Kind::capsule, rootX, 0.3 + rootY - 0.2, 0.15f, 0.05f});
            d.parts.push_back({Kind::capsule, rootX, 0.3 + rootY - 0.55, 0.15f, 0.05f});
            d.joints.push_back({0, upper, rootX, rootY, 0.0f, 0.2f, 1.2f, 0.0f, 0.0f});
            d.joints.push_back({upper, upper + 1, 0.0f, -0.175f, 0.0f, 0.175f, -1.0f,
                                leg == 0 ? 0.0f : -2.0f, leg == 0 ? 2.0f : 0.0f});
        }
    }
    return d;
}

struct DollSpot
{
    double x, y, z;
};

std::vector<DollSpot> DollSpots()
{
    std::vector<DollSpot> out;
    for (int i = 0; i < 160; ++i)
    {
        out.push_back({-6.0 + 1.5 * (i % 8), 2.0 + 1.2 * (i / 8),
                       -1.0 + 0.7 * ((i / 8) % 3) + 0.1 * (i % 8)});
    }
    return out;
}

// The cars: a 10 by 10 grid, 8 m apart.
constexpr int kCars = 100;
constexpr float kCarHalf[3] = {0.9f, 0.2f, 2.0f};
constexpr float kCarMass = 1500.0f;
constexpr float kWheelRadius = 0.3f;
constexpr float kSuspensionMin = 0.3f;
constexpr float kSuspensionMax = 0.5f;
constexpr float kSuspensionHertz = 1.5f;
constexpr float kSuspensionDamping = 0.5f;
constexpr float kMaxSteer = 0.6f;
constexpr float kThrottle = 1.0f;
constexpr float kSteer = 0.3f;

double CarX(int i)
{
    return -40.0 + 8.0 * (i % 10);
}

double CarZ(int i)
{
    return -40.0 + 8.0 * (i / 10);
}

// The wheel anchors, chassis-local: front left, front right, rear left,
// rear right.
void WheelAnchor(int w, float out[3])
{
    out[0] = (w % 2 == 0 ? 1.0f : -1.0f) * kCarHalf[0];
    out[1] = -0.9f * kCarHalf[1];
    out[2] = (w < 2 ? 1.0f : -1.0f) * (kCarHalf[2] - 2.0f * kWheelRadius);
}

constexpr int kQueries = 20000;
constexpr float kCastRadius = 0.3f;

// --- Maul3D ------------------------------------------------------------------

void Must(m3Result r, const char* what)
{
    if (r != m3_success)
    {
        std::fprintf(stderr, "maul3d: %s failed: %s\n", what, m3GetResultName(r));
        std::exit(1);
    }
}

// Maul3D's host pool, which keeps its workers spinning instead of waking
// them for each task, as Box2D's samples run its tasks on enkiTS. A task is
// split into ranges, a few per thread, which the workers and the
// calling thread claim in turn. Each claim names the task's generation,
// so a worker late from one task never takes a range of the next.
class SpinPool
{
  public:
    explicit SpinPool(int workers) : threads_(workers + 1)
    {
        for (int i = 0; i < workers; ++i)
        {
            workers_.emplace_back([this]() { Work(); });
        }
    }
    ~SpinPool()
    {
        quit_.store(true, std::memory_order_relaxed);
        for (std::thread& t : workers_)
        {
            t.join();
        }
    }
    SpinPool(const SpinPool&) = delete;
    SpinPool& operator=(const SpinPool&) = delete;

    void Start(m3TaskFunction* fn, int32_t count, int32_t grain, void* context)
    {
        int32_t most = (count + grain - 1) / grain;
        // Closes the last task before the new one is written. A worker that comes
        // late from that one would else read the new count of ranges beside the
        // old state, take a range too early, and count it as done twice. Who reads
        // the new count reads the closed state after it.
        state_.store((generation_ << 32) | 0x7FFFFFFF, std::memory_order_relaxed);
        fn_.store(fn, std::memory_order_relaxed);
        context_.store(context, std::memory_order_relaxed);
        count_.store(count, std::memory_order_relaxed);
        ranges_.store(std::min<int32_t>(most, 4 * threads_), std::memory_order_release);
        done_.store(0, std::memory_order_relaxed);
        generation_ = (state_.load(std::memory_order_relaxed) >> 32) + 1;
        state_.store(generation_ << 32, std::memory_order_release);
    }

    void Finish()
    {
        Run(generation_);
        int32_t ranges = ranges_.load(std::memory_order_relaxed);
        while (done_.load(std::memory_order_acquire) < ranges)
        {
            Pause();
        }
    }

  private:
    static void Pause()
    {
#if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#else
        std::this_thread::yield();
#endif
    }

    void Run(uint64_t generation)
    {
        for (;;)
        {
            uint64_t state = state_.load(std::memory_order_acquire);
            int32_t ranges = ranges_.load(std::memory_order_acquire);
            int32_t index = (int32_t)(uint32_t)state;
            if ((state >> 32) != generation || index >= ranges)
            {
                return;
            }
            if (!state_.compare_exchange_weak(state, state + 1, std::memory_order_acq_rel))
            {
                continue;
            }
            int32_t count = count_.load(std::memory_order_relaxed);
            int32_t start = (int32_t)((int64_t)count * index / ranges);
            int32_t end = (int32_t)((int64_t)count * (index + 1) / ranges);
            fn_.load(std::memory_order_relaxed)(start, end,
                                                context_.load(std::memory_order_relaxed));
            done_.fetch_add(1, std::memory_order_release);
        }
    }

    void Work()
    {
        uint64_t seen = 0;
        int idle = 0;
        while (!quit_.load(std::memory_order_relaxed))
        {
            uint64_t generation = state_.load(std::memory_order_acquire) >> 32;
            if (generation != seen)
            {
                seen = generation;
                Run(generation);
                idle = 0;
            }
            else if (++idle < (1 << 14))
            {
                Pause();
            }
            else
            {
                std::this_thread::yield();
            }
        }
    }

    int threads_;
    std::vector<std::thread> workers_;
    std::atomic<bool> quit_{false};
    std::atomic<uint64_t> state_{0}; // the generation, then the next range
    std::atomic<m3TaskFunction*> fn_{nullptr};
    std::atomic<void*> context_{nullptr};
    std::atomic<int32_t> count_{0};
    std::atomic<int32_t> ranges_{0};
    std::atomic<int32_t> done_{0};
    uint64_t generation_ = 0; // the calling thread's own copy
};

void* M3Enqueue(m3TaskFunction* task, int32_t itemCount, int32_t minRange, void* taskContext,
                void* userContext)
{
    auto* pool = static_cast<SpinPool*>(userContext);
    pool->Start(task, itemCount, std::max<int32_t>(minRange, 1), taskContext);
    return pool;
}

void M3Finish(void* userTask, void* userContext)
{
    (void)userContext;
    static_cast<SpinPool*>(userTask)->Finish();
}

// Maul3D's task hooks on a JobSystemThreadPool, a pool that wakes a
// sleeping thread for each job: each task is cut into at most one range
// per thread, each range a job behind the task's barrier, and the calling
// thread runs the barrier's jobs while it waits. Tasks run one at a time,
// so one barrier serves them all.
class JoltHooks
{
  public:
    explicit JoltHooks(int threads)
        : pool_(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, threads - 1), threads_(threads)
    {
        barrier_ = pool_.CreateBarrier();
    }
    ~JoltHooks()
    {
        pool_.DestroyBarrier(barrier_);
    }
    JoltHooks(const JoltHooks&) = delete;
    JoltHooks& operator=(const JoltHooks&) = delete;

    static void* Enqueue(m3TaskFunction* fn, int32_t count, int32_t minRange, void* context,
                         void* user)
    {
        auto* self = static_cast<JoltHooks*>(user);
        int32_t grain = std::max<int32_t>(minRange, 1);
        int32_t ranges = std::min<int32_t>((count + grain - 1) / grain, self->threads_);
        for (int32_t r = 0; r < ranges; ++r)
        {
            int32_t start = (int32_t)((int64_t)count * r / ranges);
            int32_t end = (int32_t)((int64_t)count * (r + 1) / ranges);
            JPH::JobHandle job = self->pool_.CreateJob(
                "m3", JPH::Color::sGreen, [fn, start, end, context]() { fn(start, end, context); });
            self->barrier_->AddJob(job);
        }
        return self;
    }

    static void Finish(void* task, void* user)
    {
        (void)user;
        auto* self = static_cast<JoltHooks*>(task);
        self->pool_.WaitForJobs(self->barrier_);
    }

  private:
    JPH::JobSystemThreadPool pool_;
    JPH::JobSystem::Barrier* barrier_ = nullptr;
    int32_t threads_;
};

class M3Side
{
  public:
    M3Side(int threads, int capacity)
    {
        const char* pool = std::getenv("M3_POOL");
        if (threads > 1 && pool != nullptr && std::strcmp(pool, "jolt") == 0)
        {
            jolt_ = std::make_unique<JoltHooks>(threads);
        }
        else if (threads > 1)
        {
            pool_ = std::make_unique<SpinPool>(threads - 1);
        }
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = {0.0f, kGravity, 0.0f};
        def.bodyCapacity = capacity;
        def.shapeCapacity = capacity;
        def.jointCapacity = capacity;
        def.vehicleCapacity = 128;
        if (pool_ != nullptr)
        {
            def.enqueueTask = M3Enqueue;
            def.finishTask = M3Finish;
            def.userTaskContext = pool_.get();
        }
        if (jolt_ != nullptr)
        {
            def.enqueueTask = JoltHooks::Enqueue;
            def.finishTask = JoltHooks::Finish;
            def.userTaskContext = jolt_.get();
        }
        Must(m3CreateWorld(&def, &world_), "m3CreateWorld");
    }
    ~M3Side()
    {
        m3DestroyWorld(world_);
    }
    M3Side(const M3Side&) = delete;
    M3Side& operator=(const M3Side&) = delete;

    m3World* World()
    {
        return world_;
    }

    void Ready()
    {
    }

    void Floor(float half)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = {0.0, -1.0, 0.0};
        m3BodyId ground;
        Must(m3CreateBody(world_, &bd, &ground), "the floor");
        m3ShapeDef sd = Shape();
        m3ShapeId shape;
        Must(m3CreateBoxShape(world_, ground, &sd, {half, 1.0f, half}, &shape), "the floor box");
    }

    m3BodyId Add(const Piece& p, bool sleeps)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = {p.x, p.y, p.z};
        bd.enableSleep = sleeps;
        m3BodyId body;
        Must(m3CreateBody(world_, &bd, &body), "a body");
        AddShape(body, p.kind, p.a, p.b);
        bodies_.push_back(body);
        return body;
    }

    void AddShape(m3BodyId body, Kind kind, float a, float b)
    {
        m3ShapeDef sd = Shape();
        m3ShapeId shape;
        if (kind == Kind::box)
        {
            Must(m3CreateBoxShape(world_, body, &sd, {a, a, a}, &shape), "a box");
        }
        else if (kind == Kind::sphere)
        {
            m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, a};
            Must(m3CreateSphereShape(world_, body, &sd, &sphere, &shape), "a sphere");
        }
        else
        {
            m3Capsule capsule = {{0.0f, -a, 0.0f}, {0.0f, a, 0.0f}, b};
            Must(m3CreateCapsuleShape(world_, body, &sd, &capsule, &shape), "a capsule");
        }
    }

    void AddDoll(const Doll& doll, const DollSpot& at)
    {
        std::vector<m3BodyId> ids;
        for (const Part& part : doll.parts)
        {
            m3BodyDef bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.position = {at.x + part.x, at.y + part.y, at.z};
            m3BodyId body;
            Must(m3CreateBody(world_, &bd, &body), "a ragdoll part");
            m3ShapeDef sd = Shape();
            m3ShapeId shape;
            if (part.kind == Kind::box)
            {
                Must(m3CreateBoxShape(world_, body, &sd, {0.2f, 0.3f, 0.12f}, &shape), "a torso");
            }
            else
            {
                AddShape(body, part.kind, part.a, part.b);
            }
            ids.push_back(body);
            bodies_.push_back(body);
        }
        for (const Socket& s : doll.joints)
        {
            m3JointId joint;
            if (s.cone >= 0.0f)
            {
                m3SphericalJointDef jd = m3DefaultSphericalJointDef();
                jd.bodyIdA = ids[(size_t)s.a];
                jd.bodyIdB = ids[(size_t)s.b];
                jd.localAnchorA = {s.ax, s.ay, 0.0f};
                jd.localAnchorB = {s.bx, s.by, 0.0f};
                jd.enableCone = true;
                jd.coneAngle = s.cone;
                Must(m3CreateSphericalJoint(world_, &jd, &joint), "a socket");
            }
            else
            {
                m3RevoluteJointDef jd = m3DefaultRevoluteJointDef();
                jd.bodyIdA = ids[(size_t)s.a];
                jd.bodyIdB = ids[(size_t)s.b];
                jd.localAnchorA = {s.ax, s.ay, 0.0f};
                jd.localAnchorB = {s.bx, s.by, 0.0f};
                jd.localAxisA = {1.0f, 0.0f, 0.0f};
                jd.localAxisB = {1.0f, 0.0f, 0.0f};
                jd.enableLimit = true;
                jd.lowerAngle = s.lower;
                jd.upperAngle = s.upper;
                Must(m3CreateRevoluteJoint(world_, &jd, &joint), "a hinge");
            }
        }
    }

    void AddCar(int i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = {CarX(i), 1.0, CarZ(i)};
        bd.enableSleep = false;
        m3BodyId chassis;
        Must(m3CreateBody(world_, &bd, &chassis), "a chassis");
        m3ShapeDef sd = Shape();
        sd.density = kCarMass / (8.0f * kCarHalf[0] * kCarHalf[1] * kCarHalf[2]);
        m3ShapeId shape;
        Must(
            m3CreateBoxShape(world_, chassis, &sd, {kCarHalf[0], kCarHalf[1], kCarHalf[2]}, &shape),
            "a chassis box");
        m3VehicleDef vd = m3DefaultVehicleDef();
        vd.chassisId = chassis;
        vd.wheelCount = 4;
        vd.maxSteerAngle = kMaxSteer;
        for (int w = 0; w < 4; ++w)
        {
            float anchor[3];
            WheelAnchor(w, anchor);
            m3WheelDef& wd = vd.wheels[w];
            wd.anchor = {anchor[0], anchor[1], anchor[2]};
            wd.direction = {0.0f, -1.0f, 0.0f};
            wd.restLength = kSuspensionMax;
            wd.travel = kSuspensionMax - kSuspensionMin;
            wd.springHertz = kSuspensionHertz;
            wd.springDampingRatio = kSuspensionDamping;
            wd.radius = kWheelRadius;
            wd.steerable = w < 2;
            wd.driven = w < 2;
            wd.brakeShare = 0.25f;
        }
        m3VehicleId vehicle;
        Must(m3CreateVehicle(world_, &vd, &vehicle), "a vehicle");
        m3DrivetrainDef dt = m3DefaultDrivetrainDef();
        m3Vehicle_SetDrivetrain(world_, vehicle, &dt);
        m3Vehicle_SetCommands(world_, vehicle, kThrottle, kSteer, 0.0f);
        bodies_.push_back(chassis);
    }

    void Step()
    {
        Must(m3World_Step(world_, kStep, kSubsteps), "m3World_Step");
    }

    void Finish(Measure* m)
    {
        double y = 0.0;
        for (m3BodyId body : bodies_)
        {
            y += m3Body_GetPosition(world_, body).y;
        }
        m->awake = m3World_GetCounters(world_).awakeCount;
        m->check = bodies_.empty() ? 0.0 : y / (double)bodies_.size();
    }

  private:
    static m3ShapeDef Shape()
    {
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.density = kDensity;
        sd.friction = kFriction;
        sd.restitution = 0.0f;
        return sd;
    }

    std::unique_ptr<SpinPool> pool_;  // outlives the world, destroyed first
    std::unique_ptr<JoltHooks> jolt_; // or this one
    m3World* world_ = nullptr;
    std::vector<m3BodyId> bodies_;
};

// --- Jolt --------------------------------------------------------------------

namespace Layers
{
constexpr JPH::ObjectLayer still = 0;
constexpr JPH::ObjectLayer moving = 1;
} // namespace Layers

class PairFilter final : public JPH::ObjectLayerPairFilter
{
  public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override
    {
        return a == Layers::moving || b == Layers::moving;
    }
};

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface
{
  public:
    JPH::uint GetNumBroadPhaseLayers() const override
    {
        return 2;
    }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override
    {
        return JPH::BroadPhaseLayer((JPH::BroadPhaseLayer::Type)layer);
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override
    {
        return (JPH::BroadPhaseLayer::Type)layer == 0 ? "still" : "moving";
    }
#endif
};

class LayerFilter final : public JPH::ObjectVsBroadPhaseLayerFilter
{
  public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer bp) const override
    {
        return layer == Layers::moving || (JPH::BroadPhaseLayer::Type)bp == 1;
    }
};

class JoltSide
{
  public:
    JoltSide(int threads, int capacity)
        : pool_(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, threads - 1),
          temp_(256u * 1024u * 1024u)
    {
        system_.Init((JPH::uint)capacity, 0, 65536 * 4, 65536 * 4, broadPhase_, layerFilter_,
                     pairFilter_);
        system_.SetGravity(JPH::Vec3(0.0f, kGravity, 0.0f));
    }
    JoltSide(const JoltSide&) = delete;
    JoltSide& operator=(const JoltSide&) = delete;

    JPH::PhysicsSystem& System()
    {
        return system_;
    }

    void Floor(float half)
    {
        JPH::BodyCreationSettings s(new JPH::BoxShape(JPH::Vec3(half, 1.0f, half)),
                                    JPH::RVec3(0.0, -1.0, 0.0), JPH::Quat::sIdentity(),
                                    JPH::EMotionType::Static, Layers::still);
        s.mFriction = kFriction;
        system_.GetBodyInterface().CreateAndAddBody(s, JPH::EActivation::DontActivate);
    }

    JPH::BodyID Add(const Piece& p, bool sleeps, float convexRadius = JPH::cDefaultConvexRadius)
    {
        JPH::BodyCreationSettings s(MakeShape(p.kind, p.a, p.b, convexRadius),
                                    JPH::RVec3(p.x, p.y, p.z), JPH::Quat::sIdentity(),
                                    JPH::EMotionType::Dynamic, Layers::moving);
        s.mAllowSleeping = sleeps;
        return AddBody(s);
    }

    void AddDoll(const Doll& doll, const DollSpot& at)
    {
        // Maul3D's joints keep their two bodies from colliding (their
        // enableConnectedCollision is off); Jolt's constraints do not, so
        // each doll's jointed pairs are kept apart by a group filter.
        JPH::Ref<JPH::GroupFilterTable> pairs =
            new JPH::GroupFilterTable((JPH::uint)doll.parts.size());
        for (const Socket& j : doll.joints)
        {
            pairs->DisableCollision((JPH::CollisionGroup::SubGroupID)j.a,
                                    (JPH::CollisionGroup::SubGroupID)j.b);
        }
        JPH::CollisionGroup::GroupID group = dolls_++;
        std::vector<JPH::Body*> parts;
        for (const Part& part : doll.parts)
        {
            JPH::RefConst<JPH::Shape> shape = part.kind == Kind::box
                                                  ? new JPH::BoxShape(JPH::Vec3(0.2f, 0.3f, 0.12f))
                                                  : MakeShape(part.kind, part.a, part.b);
            JPH::BodyCreationSettings s(shape, JPH::RVec3(at.x + part.x, at.y + part.y, at.z),
                                        JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic,
                                        Layers::moving);
            s.mCollisionGroup =
                JPH::CollisionGroup(pairs, group, (JPH::CollisionGroup::SubGroupID)parts.size());
            JPH::BodyID id = AddBody(s);
            JPH::BodyLockWrite lock(system_.GetBodyLockInterfaceNoLock(), id);
            parts.push_back(&lock.GetBody());
        }
        for (const Socket& j : doll.joints)
        {
            JPH::Body& a = *parts[(size_t)j.a];
            JPH::Body& b = *parts[(size_t)j.b];
            JPH::RVec3 anchor = a.GetPosition() + JPH::Vec3(j.ax, j.ay, 0.0f);
            JPH::Constraint* c;
            if (j.cone >= 0.0f)
            {
                JPH::SwingTwistConstraintSettings s;
                s.mPosition1 = s.mPosition2 = anchor;
                s.mTwistAxis1 = s.mTwistAxis2 = JPH::Vec3::sAxisZ();
                s.mPlaneAxis1 = s.mPlaneAxis2 = JPH::Vec3::sAxisX();
                s.mNormalHalfConeAngle = s.mPlaneHalfConeAngle = j.cone;
                s.mTwistMinAngle = -JPH::JPH_PI;
                s.mTwistMaxAngle = JPH::JPH_PI;
                c = s.Create(a, b);
            }
            else
            {
                JPH::HingeConstraintSettings s;
                s.mPoint1 = s.mPoint2 = anchor;
                s.mHingeAxis1 = s.mHingeAxis2 = JPH::Vec3::sAxisX();
                s.mNormalAxis1 = s.mNormalAxis2 = JPH::Vec3::sAxisY();
                s.mLimitsMin = j.lower;
                s.mLimitsMax = j.upper;
                c = s.Create(a, b);
            }
            system_.AddConstraint(c);
        }
    }

    void AddCar(int i)
    {
        JPH::BodyCreationSettings s(
            new JPH::BoxShape(JPH::Vec3(kCarHalf[0], kCarHalf[1], kCarHalf[2])),
            JPH::RVec3(CarX(i), 1.0, CarZ(i)), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic,
            Layers::moving);
        s.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        s.mMassPropertiesOverride.mMass = kCarMass;
        s.mAllowSleeping = false;
        JPH::BodyID id = AddBody(s);
        JPH::VehicleConstraintSettings vehicle;
        for (int w = 0; w < 4; ++w)
        {
            float anchor[3];
            WheelAnchor(w, anchor);
            auto* wheel = new JPH::WheelSettingsWV;
            wheel->mPosition = JPH::Vec3(anchor[0], anchor[1], anchor[2]);
            wheel->mSuspensionMinLength = kSuspensionMin;
            wheel->mSuspensionMaxLength = kSuspensionMax;
            wheel->mSuspensionSpring.mFrequency = kSuspensionHertz;
            wheel->mSuspensionSpring.mDamping = kSuspensionDamping;
            wheel->mRadius = kWheelRadius;
            wheel->mMaxSteerAngle = w < 2 ? kMaxSteer : 0.0f;
            if (w < 2)
            {
                wheel->mMaxHandBrakeTorque = 0.0f;
            }
            vehicle.mWheels.push_back(wheel);
        }
        auto* controller = new JPH::WheeledVehicleControllerSettings;
        controller->mDifferentials.resize(1);
        controller->mDifferentials[0].mLeftWheel = 0;
        controller->mDifferentials[0].mRightWheel = 1;
        vehicle.mController = controller;
        JPH::BodyLockWrite lock(system_.GetBodyLockInterfaceNoLock(), id);
        auto* constraint = new JPH::VehicleConstraint(lock.GetBody(), vehicle);
        constraint->SetVehicleCollisionTester(tester_);
        static_cast<JPH::WheeledVehicleController*>(constraint->GetController())
            ->SetDriverInput(kThrottle, kSteer, 0.0f, 0.0f);
        system_.AddConstraint(constraint);
        system_.AddStepListener(constraint);
        vehicles_.push_back(constraint);
    }

    void Ready()
    {
        system_.OptimizeBroadPhase();
    }

    void Step()
    {
        JPH::EPhysicsUpdateError e = system_.Update(kStep, 1, &temp_, &pool_);
        if (e != JPH::EPhysicsUpdateError::None)
        {
            std::fprintf(stderr, "jolt: the step reported error %u\n", (unsigned)e);
            std::exit(1);
        }
    }

    void Finish(Measure* m)
    {
        JPH::BodyInterface& bi = system_.GetBodyInterfaceNoLock();
        double y = 0.0;
        for (JPH::BodyID id : bodies_)
        {
            y += (double)bi.GetPosition(id).GetY();
        }
        m->awake = (int64_t)system_.GetNumActiveBodies(JPH::EBodyType::RigidBody);
        m->check = bodies_.empty() ? 0.0 : y / (double)bodies_.size();
    }

    ~JoltSide()
    {
        for (JPH::VehicleConstraint* v : vehicles_)
        {
            system_.RemoveStepListener(v);
        }
    }

  private:
    static JPH::RefConst<JPH::Shape> MakeShape(Kind kind, float a, float b,
                                               float convexRadius = JPH::cDefaultConvexRadius)
    {
        if (kind == Kind::box)
        {
            return new JPH::BoxShape(JPH::Vec3::sReplicate(a), convexRadius);
        }
        if (kind == Kind::sphere)
        {
            return new JPH::SphereShape(a);
        }
        return new JPH::CapsuleShape(a, b);
    }

    JPH::BodyID AddBody(JPH::BodyCreationSettings& s)
    {
        s.mFriction = kFriction;
        s.mRestitution = 0.0f;
        JPH::BodyID id = system_.GetBodyInterface().CreateAndAddBody(s, JPH::EActivation::Activate);
        if (id.IsInvalid())
        {
            std::fprintf(stderr, "jolt: a body was refused\n");
            std::exit(1);
        }
        bodies_.push_back(id);
        return id;
    }

    JPH::JobSystemThreadPool pool_; // no workers on one thread
    JPH::TempAllocatorImpl temp_;
    BroadPhaseLayers broadPhase_;
    LayerFilter layerFilter_;
    PairFilter pairFilter_;
    JPH::PhysicsSystem system_;
    JPH::Ref<JPH::VehicleCollisionTester> tester_ =
        new JPH::VehicleCollisionTesterRay(Layers::moving);
    std::vector<JPH::BodyID> bodies_;
    std::vector<JPH::VehicleConstraint*> vehicles_;
    JPH::CollisionGroup::GroupID dolls_ = 0;
};

// --- The scenes, each on either side ----------------------------------------

// The steps a scene runs when the fourth argument overrides them; 0
// keeps each scene's own.
int g_steps = 0;

template <class Side> Measure Steps(Side& side, int steps)
{
    steps = g_steps > 0 ? g_steps : steps;
    Measure m;
    Timer t;
    t.Start();
    for (int i = 0; i < steps; ++i)
    {
        side.Step();
    }
    t.Stop(&m);
    m.units = steps;
    side.Finish(&m);
    return m;
}

// Jolt's pyramid boxes have no convex radius, to force more collisions.
void AddStackBox(M3Side& side, const Piece& p)
{
    side.Add(p, false);
}

void AddStackBox(JoltSide& side, const Piece& p)
{
    side.Add(p, false, 0.0f);
}

template <class Side> Measure Stack(int threads)
{
    std::vector<Piece> pieces = StackPieces();
    Side side(threads, 2048);
    side.Floor(50.0f);
    for (const Piece& p : pieces)
    {
        AddStackBox(side, p);
    }
    side.Ready();
    return Steps(side, 300);
}

template <class Side> Measure Ragdolls(int threads)
{
    Doll doll = MakeDoll();
    Side side(threads, 2048);
    side.Floor(50.0f);
    for (const DollSpot& at : DollSpots())
    {
        side.AddDoll(doll, at);
    }
    side.Ready();
    return Steps(side, 600);
}

template <class Side> Measure Sleep(int threads)
{
    Side side(threads, 12000);
    side.Floor(100.0f);
    for (const Piece& p : RainPieces())
    {
        side.Add(p, true);
    }
    side.Ready();
    return Steps(side, 900);
}

template <class Side> Measure Vehicles(int threads)
{
    Side side(threads, 256);
    side.Floor(200.0f);
    for (int i = 0; i < kCars; ++i)
    {
        side.AddCar(i);
    }
    side.Ready();
    return Steps(side, 600);
}

struct QueryPoint
{
    double x, z;
};

std::vector<QueryPoint> QueryPoints()
{
    std::vector<QueryPoint> out;
    uint64_t rng = 0xCA57ull;
    for (int i = 0; i < kQueries; ++i)
    {
        out.push_back({Uniform(&rng, -50.0, 50.0), Uniform(&rng, -50.0, 50.0)});
    }
    return out;
}

constexpr double kQueryTop = 30.0;
constexpr float kQueryLength = 35.0f;

void Rays(M3Side& side, const std::vector<QueryPoint>& at, Measure* m)
{
    m3QueryFilter filter = m3DefaultQueryFilter();
    int64_t hits = 0;
    double sum = 0.0;
    Timer t;
    t.Start();
    for (const QueryPoint& q : at)
    {
        m3CastHit hit;
        if (m3World_CastRayClosest(side.World(), {q.x, kQueryTop, q.z}, {0.0f, -kQueryLength, 0.0f},
                                   filter, &hit))
        {
            ++hits;
            sum += hit.fraction;
        }
    }
    t.Stop(m);
    m->units = (int64_t)at.size();
    m->awake = hits;
    m->check = hits == 0 ? 0.0 : sum / (double)hits;
}

void Casts(M3Side& side, const std::vector<QueryPoint>& at, Measure* m)
{
    m3QueryFilter filter = m3DefaultQueryFilter();
    int64_t hits = 0;
    double sum = 0.0;
    Timer t;
    t.Start();
    for (const QueryPoint& q : at)
    {
        m3CastHit hit;
        if (m3World_CastSphereClosest(side.World(), {q.x, kQueryTop, q.z}, kCastRadius,
                                      {0.0f, -kQueryLength, 0.0f}, filter, &hit))
        {
            ++hits;
            sum += hit.fraction;
        }
    }
    t.Stop(m);
    m->units = (int64_t)at.size();
    m->awake = hits;
    m->check = hits == 0 ? 0.0 : sum / (double)hits;
}

void Rays(JoltSide& side, const std::vector<QueryPoint>& at, Measure* m)
{
    const JPH::NarrowPhaseQuery& query = side.System().GetNarrowPhaseQuery();
    int64_t hits = 0;
    double sum = 0.0;
    Timer t;
    t.Start();
    for (const QueryPoint& q : at)
    {
        JPH::RRayCast ray(JPH::RVec3(q.x, kQueryTop, q.z), JPH::Vec3(0.0f, -kQueryLength, 0.0f));
        JPH::RayCastResult hit;
        if (query.CastRay(ray, hit))
        {
            ++hits;
            sum += hit.mFraction;
        }
    }
    t.Stop(m);
    m->units = (int64_t)at.size();
    m->awake = hits;
    m->check = hits == 0 ? 0.0 : sum / (double)hits;
}

void Casts(JoltSide& side, const std::vector<QueryPoint>& at, Measure* m)
{
    const JPH::NarrowPhaseQuery& query = side.System().GetNarrowPhaseQuery();
    JPH::RefConst<JPH::Shape> ball = new JPH::SphereShape(kCastRadius);
    JPH::ShapeCastSettings settings;
    int64_t hits = 0;
    double sum = 0.0;
    Timer t;
    t.Start();
    for (const QueryPoint& q : at)
    {
        JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(
            ball, JPH::Vec3::sOne(), JPH::RMat44::sTranslation(JPH::RVec3(q.x, kQueryTop, q.z)),
            JPH::Vec3(0.0f, -kQueryLength, 0.0f));
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> closest;
        query.CastShape(cast, settings, JPH::RVec3::sZero(), closest);
        if (closest.HadHit())
        {
            ++hits;
            sum += closest.mHit.mFraction;
        }
    }
    t.Stop(m);
    m->units = (int64_t)at.size();
    m->awake = hits;
    m->check = hits == 0 ? 0.0 : sum / (double)hits;
}

// The settled sleep scene, then the rays and the casts.
template <class Side> void Queries(int threads, Measure* rays, Measure* casts)
{
    Side side(threads, 12000);
    side.Floor(100.0f);
    for (const Piece& p : RainPieces())
    {
        side.Add(p, true);
    }
    side.Ready();
    for (int i = 0; i < 900; ++i)
    {
        side.Step();
    }
    std::vector<QueryPoint> at = QueryPoints();
    Rays(side, at, rays);
    Casts(side, at, casts);
}

// --- The report --------------------------------------------------------------

struct Row
{
    const char* scene;
    const char* unit;
    Measure m3;
    Measure jolt;
};

void Keep(Measure* best, const Measure& run)
{
    if (best->units == 0 || run.ms < best->ms)
    {
        *best = run;
    }
}

void Print(const Row& r, int threads)
{
    double m3Each = r.m3.ms * 1.0e3 / (double)r.m3.units;
    double joltEach = r.jolt.ms * 1.0e3 / (double)r.jolt.units;
    std::printf("| %s | %d | %.1f | %.1f | %.2f |", r.scene, threads, m3Each, joltEach,
                m3Each / joltEach);
    if (r.m3.instructions >= 0 && r.jolt.instructions >= 0)
    {
        double a = (double)r.m3.instructions / (double)r.m3.units;
        double b = (double)r.jolt.instructions / (double)r.jolt.units;
        std::printf(" %.0f | %.0f | %.2f |", a, b, a / b);
    }
    else
    {
        std::printf(" - | - | - |");
    }
    std::printf(" %lld, %.3f | %lld, %.3f |\n", (long long)r.m3.awake, r.m3.check,
                (long long)r.jolt.awake, r.jolt.check);
    std::fflush(stdout);
}

bool Wanted(const char* only, const char* name)
{
    return only == nullptr || std::strcmp(only, name) == 0;
}

} // namespace

int main(int argc, char** argv)
{
    int threads = argc > 1 ? std::atoi(argv[1]) : 1;
    int repeats = argc > 2 ? std::atoi(argv[2]) : 3;
    const char* only = argc > 3 ? argv[3] : nullptr;
    g_steps = argc > 4 ? std::atoi(argv[4]) : 0;
    if (threads < 1 || repeats < 1)
    {
        std::fprintf(stderr, "usage: jolt_differential [threads] [repeats] [scene]\n");
        return 2;
    }
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();

    std::printf("Maul3D %d.%d.%d against Jolt Physics %d.%d.%d, %d thread%s, best of %d\n",
                M3_VERSION_MAJOR, M3_VERSION_MINOR, M3_VERSION_PATCH, JPH_VERSION_MAJOR,
                JPH_VERSION_MINOR, JPH_VERSION_PATCH, threads, threads == 1 ? "" : "s", repeats);
    std::printf("| Scene | Threads | Maul3D us a unit | Jolt us a unit | Ratio | Maul3D "
                "instructions a unit | Jolt instructions a unit | Ratio | Maul3D awake or hits, "
                "check | Jolt awake or hits, check |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|\n");

    // Each side builds its own pool for each run, so neither inherits
    // the other's warm threads.
    struct Plain
    {
        const char* name;
        Measure (*m3)(int);
        Measure (*jolt)(int);
    };
    const Plain plain[] = {
        {"stack", Stack<M3Side>, Stack<JoltSide>},
        {"ragdolls", Ragdolls<M3Side>, Ragdolls<JoltSide>},
        {"sleep", Sleep<M3Side>, Sleep<JoltSide>},
        {"vehicles", Vehicles<M3Side>, Vehicles<JoltSide>},
    };
    for (const Plain& s : plain)
    {
        if (!Wanted(only, s.name))
        {
            continue;
        }
        Row row{s.name, "step", {}, {}};
        for (int r = 0; r < repeats; ++r)
        {
            Keep(&row.m3, s.m3(threads));
            Keep(&row.jolt, s.jolt(threads));
        }
        Print(row, threads);
    }
    if (Wanted(only, "queries"))
    {
        Row rays{"rays", "ray", {}, {}};
        Row casts{"sphere casts", "cast", {}, {}};
        for (int r = 0; r < repeats; ++r)
        {
            Measure a, b;
            Queries<M3Side>(threads, &a, &b);
            Keep(&rays.m3, a);
            Keep(&casts.m3, b);
            Queries<JoltSide>(threads, &a, &b);
            Keep(&rays.jolt, a);
            Keep(&casts.jolt, b);
        }
        Print(rays, 1);
        Print(casts, 1);
    }

    JPH::UnregisterTypes();
    delete JPH::Factory::sInstance;
    JPH::Factory::sInstance = nullptr;
    return 0;
}
