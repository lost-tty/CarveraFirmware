#pragma once

#include "modules/communication/utils/GcodeLine.h"

#include <cstdint>
#include <cstdio>
#include <cstring>

namespace gcode {

// RS274 execution order of the commands in one block.
// Smoothie-specific M codes (OTHER_M) keep their traditional place after motion.
enum Rank : uint8_t {
    FEED_MODE, TOOL_CHANGE, SPINDLE, COOLANT, DWELL, PLANE, UNITS, CUTTER_COMP,
    TOOL_OFFSET, WCS, PATH, STROKE, DISTANCE, RETRACT, NON_MODAL, MOTION, OTHER_M, STOP
};

enum CmdFlag : uint8_t {
    AXIS_WORDS  = 1, // takes the axis words itself, so it cannot share a block with a motion word
    NEEDS_HOMED = 2, // probing, tool change and the ATC moves: refused on an unhomed machine
    WHEN_HALTED = 4, // still runs while halted: status queries and things that turn stuff off
    DRAINS      = 8, // reads or sets where the machine is, so the queue has to be empty first
};

struct Class { uint8_t group; Rank rank; uint8_t flags; }; // group 0: may be combined freely

inline bool is_command(const Word &w) { return w.letter == 'G' || w.letter == 'M'; }
inline bool is_axis(char letter) { return strchr("XYZABC", letter) != nullptr; }
inline bool is_move_word(char letter) { return strchr("XYZABCIJKRF", letter) != nullptr; }

inline Class classify(const Word &w)
{
    unsigned n = w.value;
    if (w.letter == 'G') {
        if (n <= 3 || n == 73 || (n >= 80 && n <= 89)) return {1, MOTION, 0};
        if (n == 38) return {1, MOTION, uint8_t(NEEDS_HOMED | DRAINS)};
        switch (n) {
            case 4:  return {0, DWELL, DRAINS};
            case 10: return {0, NON_MODAL, AXIS_WORDS};
            case 17: case 18: case 19: return {2, PLANE, 0};
            case 20: case 21: return {6, UNITS, 0};
            case 22: return {16, STROKE, AXIS_WORDS};
            case 23: return {16, STROKE, 0};
            case 28: return {0, NON_MODAL, uint8_t(AXIS_WORDS | DRAINS)};
            case 29: case 30: case 31: case 32: return {0, NON_MODAL, uint8_t(AXIS_WORDS | NEEDS_HOMED | DRAINS)};
            case 40: case 41: case 42: return {7, CUTTER_COMP, 0};
            case 43: case 49: return {8, TOOL_OFFSET, 0};
            case 52: return {0, NON_MODAL, uint8_t(AXIS_WORDS | DRAINS)};
            case 54: case 55: case 56: case 57: case 58: case 59: return {12, WCS, 0};
            case 61: case 64: return {13, PATH, 0};
            case 90: case 91: return {uint8_t(w.subcode == 0 ? 3 : 4), DISTANCE, 0};
            case 92: return {0, NON_MODAL, uint8_t((w.subcode == 0 ? AXIS_WORDS : 0) | DRAINS)};
            case 93: case 94: case 95: return {5, FEED_MODE, 0};
            case 98: case 99: return {10, RETRACT, 0};
        }
        return {0, NON_MODAL, 0};
    }
    switch (n) {
        case 0: case 1: case 60: case 600: return {14, STOP, 0};
        case 2: case 30: return {14, STOP, WHEN_HALTED};
        case 6: return {15, TOOL_CHANGE, NEEDS_HOMED};
        case 3: case 4: return {16, SPINDLE, 0};
        case 5: return {16, SPINDLE, WHEN_HALTED};
        case 7: case 8: return {0, COOLANT, 0};
        case 9: return {0, COOLANT, WHEN_HALTED};
        case 48: case 49: return {17, OTHER_M, 0};
        case 80: case 81: case 105: case 106: case 107: case 114: case 119: case 503: case 911:
            return {0, OTHER_M, WHEN_HALTED};
        case 491: case 495: case 496: return {0, OTHER_M, NEEDS_HOMED};
    }
    return {0, OTHER_M, 0};
}

inline bool allowed_when_halted(const Words &words)
{
    for (const Word &w : words) {
        if (!is_command(w)) {
            if (is_axis(w.letter)) return false;
            continue;
        }
        if (!(classify(w).flags & WHEN_HALTED))
            return false;
    }
    return true;
}

// A mode setting: axis words next to it are a move in the modal motion (G90 X10), unlike settings M codes (M92 X80).
inline bool is_modal_setting(Class c)
{
    return c.rank != DWELL && c.rank != NON_MODAL && c.rank != OTHER_M
        && c.rank != STOP && c.rank != TOOL_CHANGE && c.rank != MOTION;
}

// The commands of one G-code line in RS274 execution order, with implied modal motions synthesized.
struct Plan {
    static const uint8_t MAX_BLOCKS = 8;
    struct Cmd {
        uint8_t index:5;
        uint8_t block:3;
        uint8_t rank:6;
        uint8_t mcs:1;
        uint8_t implied:1;
    };
    Cmd order[Words::MAX];
    uint8_t n_order;
    Words all; // the line's words, then any implied ones
    uint8_t block_of[Words::MAX];
    uint32_t mark;
    bool no_smooth;

    static void insert_cmd(Plan &p, size_t pos, const Cmd &c)
    {
        memmove(p.order + pos + 1, p.order + pos, (p.n_order - pos) * sizeof(Cmd));
        p.order[pos] = c;
        p.n_order++;
    }

    static bool build(const Words &words, uint32_t mark, bool no_smooth,
                      uint8_t modal_motion, uint8_t modal_cycle,
                      Plan &p, char *err, size_t err_room)
    {
        struct Blk { bool mcs; bool motion; bool axis_code; bool axis; bool feed; bool settings_only; };
        Blk blocks[MAX_BLOCKS];
        size_t n_blocks = 1;
        blocks[0] = Blk{false, false, false, false, false, true};
        p.n_order = 0;
        p.no_smooth = no_smooth;
        p.all = words;
        p.mark = mark;
        memset(p.block_of, 0, sizeof(p.block_of));
        uint32_t groups = 0;

        for (size_t i = 0; i < words.size(); i++) {
            const Word &w = words[i];
            Blk *b = &blocks[n_blocks - 1];
            if (!is_command(w)) {
                if (is_axis(w.letter)) b->axis = true;
                if (w.letter == 'F') b->feed = true;
                p.block_of[i] = n_blocks - 1;
                continue;
            }
            Class c = classify(w);
            bool g53 = w.letter == 'G' && w.value == 53;
            if ((g53 && b->motion) || (c.group != 0 && (groups & (1u << c.group)))) {
                if (n_blocks == MAX_BLOCKS) {
                    snprintf(err, err_room, "too many blocks in one line");
                    return false;
                }
                blocks[n_blocks++] = Blk{false, false, false, false, false, true};
                b = &blocks[n_blocks - 1];
                groups = 0;
            }
            p.block_of[i] = n_blocks - 1;
            if (g53) {
                b->mcs = true;
                continue;
            }
            groups |= 1u << c.group;
            if (c.rank == MOTION) b->motion = true;
            if (c.flags & AXIS_WORDS) b->axis_code = true;
            if (!is_modal_setting(c) || (c.flags & AXIS_WORDS)) b->settings_only = false;
            size_t pos = p.n_order;
            while (pos > 0 && (p.order[pos - 1].block > p.block_of[i] ||
                               (p.order[pos - 1].block == p.block_of[i] && p.order[pos - 1].rank > c.rank)))
                pos--;
            insert_cmd(p, pos, Cmd{uint8_t(i), p.block_of[i], c.rank, 0, 0});
        }

        // A block whose commands are only mode settings moves with modal motion when it has axis words or G53 (F alone: G1).
        for (size_t k = 0; k < n_blocks; k++) {
            Blk &b = blocks[k];
            if (b.motion || !(b.mcs || (b.settings_only && (b.axis || b.feed)))) continue;
            uint8_t modal = b.axis || b.mcs ? (modal_cycle != 0 ? modal_cycle : modal_motion) : 1;
            if (!p.all.push_back(Word{.letter = 'G', .subcode = 0, .has_value = true, .value = float(modal)})) {
                snprintf(err, err_room, "too many words");
                return false;
            }
            p.block_of[p.all.size() - 1] = k;
            size_t pos = p.n_order;
            while (pos > 0 && (p.order[pos - 1].block > k ||
                               (p.order[pos - 1].block == k && p.order[pos - 1].rank > MOTION)))
                pos--;
            insert_cmd(p, pos, Cmd{uint8_t(p.all.size() - 1), uint8_t(k), MOTION, 0, 1});
            b.motion = true;
        }

        for (size_t n = 0; n < p.n_order; n++) {
            const Cmd &c = p.order[n];
            const Word &w = p.all[c.index];
            Blk &b = blocks[c.block];
            if (c.rank == MOTION && b.mcs && w.value > 1) {
                snprintf(err, err_room, "G53 needs G0 or G1");
                return false;
            }
            if (c.rank == MOTION && b.axis_code) {
                snprintf(err, err_room, "G10/G22/G28/G30/G52/G92 cannot share a line with a motion word");
                return false;
            }
        }
        for (size_t i = 0; i < words.size(); i++) {
            const Word &w = words[i];
            if (!w.has_value && (blocks[p.block_of[i]].motion || blocks[p.block_of[i]].axis_code) && is_move_word(w.letter)) {
                snprintf(err, err_room, "%c needs a value", w.letter);
                return false;
            }
        }

        // T or S alone
        if (p.n_order == 0)
            insert_cmd(p, 0, Cmd{uint8_t(words.size()), 0, OTHER_M, 0, 1});

        for (size_t n = 0; n < p.n_order; n++)
            p.order[n].mcs = blocks[p.order[n].block].mcs;

        return true;
    }
};

} // namespace gcode
