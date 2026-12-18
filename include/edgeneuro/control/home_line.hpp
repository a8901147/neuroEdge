#pragma once

#include <cstdint>

namespace edgeneuro::home_line {

// The homing command from run_demo_live.py --mearm: "R\n" as a whole line ('\r' ignored). An 'R' among other bytes
// (noise on the wire, or a line damaged by a lost byte) does not start homing. Fed one received byte at a time, like
// the other command parsers.
class Parser {
public:
    // true when `b` completed an "R" line
    bool feed(uint8_t b) {
        if (b == static_cast<uint8_t>('\r')) return false;
        if (b == static_cast<uint8_t>('\n')) {
            const bool home = state_ == State::SawR;
            state_ = State::LineStart;
            return home;
        }
        state_ = (state_ == State::LineStart && b == static_cast<uint8_t>('R')) ? State::SawR : State::InLine;
        return false;
    }

private:
    enum class State : uint8_t { LineStart, SawR, InLine };
    State state_ = State::LineStart;
};

}  // namespace edgeneuro::home_line
