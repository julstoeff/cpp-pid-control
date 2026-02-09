template <typename T>
class TimeStep {
public:
    TimeStep() {
        reset();
    }

    T getDeltaTime() {
        auto now = std::chrono::steady_clock::now();
        std::chrono::duration<T> timeDiff = now - lastTime_;
        T dt = timeDiff.count();
        lastTime_ = now;
        return dt;
    }

    void reset() {
        lastTime_ = std::chrono::steady_clock::now();
    }

private:
    std::chrono::steady_clock::time_point lastTime_;
};
