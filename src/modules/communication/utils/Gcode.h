/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef GCODE_H
#define GCODE_H

#include "GcodeLine.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

using std::string;

// One command word (G or M) of a line plus all of the line's parameter words.
class Gcode {
    public:
        Gcode() : mark(0) {}
        Gcode(const string& text, uint32_t mark = 0);
        // index of the command in words, or words.size() for a line without G or M
        Gcode(const gcode::Words& words, size_t index, uint32_t mark);

        bool has_letter(char letter) const { return find(letter) != nullptr; }
        float get_value(char letter) const;
        int get_int(char letter) const;
        uint32_t get_uint(char letter) const;
        int get_num_args() const;
        std::map<char,float> get_args() const;
        const gcode::Words& get_words() const { return words; }

        bool has_g() const { return command.letter == 'G'; }
        bool has_m() const { return command.letter == 'M'; }
        unsigned g() const { return has_g() ? unsigned(command.value) : 0; }
        unsigned m() const { return has_m() ? unsigned(command.value) : 0; }
        uint8_t subcode() const { return command.subcode; }

        gcode::Word command{};  // the G or M word, letter 0 for a line without one
        uint32_t mark;
        bool mcs{false};        // G53: this motion is in machine coordinates
        bool no_smooth{false};  // exact-stop boundary (single-step or breakpoint)

        string error_text;
        string text;        // the part of the line that is not g-code

    private:
        const gcode::Word* find(char letter) const;
        static bool is_parameter(char letter) { return letter != 'G' && letter != 'M' && letter != 'T'; }

        gcode::Words words;
};

#endif
