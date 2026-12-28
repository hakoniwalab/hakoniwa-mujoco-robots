#pragma once

#include <cmath>

class DoubleClick
{
public:
    void Press(double time, double x, double y, bool ctrl)
    {
        if (ctrl) {
            Cancel();
            return;
        }
        const bool second = state_ == State::Waiting && WithinTime(time) && WithinDistance(x, y);
        state_ = second ? State::Second : State::First;
        press_time_ = time;
        press_x_ = x;
        press_y_ = y;
    }

    bool Release(double time, double x, double y, bool ctrl)
    {
        if (ctrl || !WithinDistance(x, y)) {
            Cancel();
            return false;
        }
        if (state_ == State::First) {
            state_ = State::Waiting;
            return false;
        }
        const bool clicked = state_ == State::Second && WithinTime(time);
        Cancel();
        return clicked;
    }

    void Move(double x, double y)
    {
        if ((state_ == State::First || state_ == State::Second) && !WithinDistance(x, y)) {
            Cancel();
        }
    }

    void Cancel()
    {
        state_ = State::Idle;
    }

private:
    enum class State
    {
        Idle,
        First,
        Waiting,
        Second
    };

    bool WithinTime(double time) const
    {
        return time >= press_time_ && time <= press_time_ + 0.4;
    }

    bool WithinDistance(double x, double y) const
    {
        return std::hypot(x - press_x_, y - press_y_) <= 5.0;
    }

    State state_ {State::Idle};
    double press_time_ {0.0};
    double press_x_ {0.0};
    double press_y_ {0.0};
};
