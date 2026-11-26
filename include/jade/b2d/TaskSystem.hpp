#pragma once

namespace jade::b2d
{
    // Lets the engine run Box2D's parallel work on its own job system.
    // Optional: with none given, Box2D uses its own defaults.
    class TaskSystem
    {
    public:
        // Same shape as Box2D's task callback
        using TaskFn = void(void*);

        TaskSystem() = default;
        TaskSystem(const TaskSystem&) = delete;
        TaskSystem& operator=(const TaskSystem&) = delete;
        virtual ~TaskSystem() = default;

        // Also becomes the world's worker count
        [[nodiscard]] virtual int GetWorkerCount() const noexcept = 0;

        // Run pTask(pTaskContext), now or on a worker. Return a handle for Finish, or nullptr if already done.
        virtual void* Enqueue(TaskFn* pTask, void* pTaskContext) = 0;
        // Block until the task behind pUserTask completes. Only called for non-null handles.
        virtual void Finish(void* pUserTask) = 0;
    };

    // Runs every task immediately on the calling thread. Reference for adapters, and used by tests.
    class InlineTaskSystem final : public TaskSystem
    {
    public:
        [[nodiscard]] int GetWorkerCount() const noexcept override
        {
            return 1;
        }

        void* Enqueue(TaskFn* pTask, void* pTaskContext) override
        {
            pTask(pTaskContext);
            return nullptr;
        }

        void Finish(void*) override
        {
        }
    };
} // namespace jade::b2d
