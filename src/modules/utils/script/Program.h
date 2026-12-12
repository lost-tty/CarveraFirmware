#pragma once

#include "SimpleShell.h"

#include "libs/Module.h"
#include "libs/Killable.h"
#include "utils/Parameters.h"
#include "GcodePlan.h"
#include "Macros.h"

#include <atomic>
#include <deque>
#include <string>

class Program : public Module, public Killable {
public:
    void on_module_loaded() override;
    void kill() override {}
    void cleanup() override;
    static void trace_shell(void *self, const char *name, std::string args, StreamOutput *stream);
    static void macro_shell(void *self, const char *name, std::string args, StreamOutput *stream);
    static const SimpleShell::Sub<Program> MACRO_SUBS[];
    void macro_list(std::string args, StreamOutput *stream);
    void macro_params(std::string args, StreamOutput *stream);
    SimpleShell::RegisteredTable shell_slot;

    Macros &macros() { return files; }
    void file_changed(const char *path);
    // the runner, the job's sources and the macro names change on the player task and the
    // main loop and are read on both; it is held across the job's file reads
    struct Guard {
        Guard();
        ~Guard();
    };
    bool load_job(const std::string &path, std::string &err);   // waits for resume
    bool unload();
    bool call(const char *sub, const float *args, unsigned nargs, StreamOutput *reply,
              std::string &err);
    bool run_sub(const char *sub);   // false: there is none or it cannot start

    void run_mdi(const char *text, size_t len, StreamOutput *stream);
    void unlock();
    void home(StreamOutput *stream);
    bool buffer_line(const std::string &line, StreamOutput *stream, std::string &err);
    void drop_buffered();

    bool waits_for_blocks() const { return stopping || stepper.fencing; }
    void service();
    unsigned played_line();          // the job line the machine has reached
    std::string place(uint32_t mark) const;   // "file.ngc:12", empty for none
    struct Head {
        const char *path;
        uint32_t size;
        unsigned line;      // the machine's
        unsigned read;      // the program's
        bool job;
        int frame;          // the runner's, -1: returned
    };
    std::string args(const Head &h) const { return h.frame < 0 ? "" : runner->frame_args(h.frame); }
    unsigned heads(Head *out);   // the job's first, then each sub the machine is in
    enum Outcome { DONE, STOPPED, HALTED };
    bool takes_console() const { return !playing() || pause != NONE; }
    bool busy() const { return ending || runner->running(); }
    bool running() const { return busy() && !frozen(); }
    bool in_sub() const { return runner->running() && !runner->at_main(); }
    bool playing() const { return source.job() >= 0; }
    const char *job_name() const;
    unsigned job_size() const;
    unsigned job_read() const;

    bool suspended() const { return pause != NONE; }
    bool paused() const { return pause != NONE && !step_running(); }
    enum HostJobState : uint8_t { HOST_RUNNING = 1 << 0, HOST_PAUSED = 1 << 1 };
    uint8_t host_job_state() const { return published_host_state.load(std::memory_order_acquire); }
    void drain_halt_cleanup();
    bool loaded() const { return waiting; }
    bool stepping() const { return stepper.stop_depth != 0; }
    uint8_t get_modal_command() const { return modal_cycle != 0 ? modal_cycle : modal_motion; }
    bool set_modal_command(unsigned g); // G0..G3 or G81..G89, without moving
    float get_cycle_initial() const { return cycle_initial; }
    void suspend();
    void pause_all(const char *msg = nullptr);
    void resume();
    size_t pause_message(char *out, size_t cap) const;
    enum Step { INTO, OVER, OUT };
    bool step(Step how);   // resume, pause before the next line on that level
    void ask_pause(const char *msg = nullptr);  // at the next job line
    bool cancel_pause();
    bool jump(unsigned line, std::string &err);
    void stop();            // the job and any sub on it, or a sub alone

    static const unsigned MAX_BREAKPOINTS = 8;
    bool toggle_breakpoint(unsigned &line, bool &added, const char **err = nullptr);
    void clear_breakpoints();
    bool has_breakpoint(unsigned line) const;
    unsigned get_breakpoints(uint32_t *out) const;

private:
    enum Next : uint8_t { NOTHING, LINE, MORE };
    struct SourceLine {
        std::string text;
        uint32_t mark= 0;
        const gcode::ParamStore *params= nullptr;
        bool no_smooth= false;
    };
    bool call_line(const std::string &line, StreamOutput *reply, std::string &err);
    bool remap(const char *sub, const gcode::Plan &plan, uint8_t block, std::string &err);
    Next step(SourceLine &msg);
    void refused(uint32_t mark);
    void park(const SourceLine &msg);
    bool stop_after_queued(uint32_t mark);
    bool can_call(std::string &err) const;
    bool called(const char *sub, StreamOutput *reply, bool on_job);
    Next advance(SourceLine &msg);
    bool frozen() const { return pause == ALL || (pause == JOB && !in_sub()); }
    void finish();
    void stop_at(uint32_t at);
    void note_calls();
    unsigned chain(uint32_t mark, uint32_t *out) const;   // the mark and its callers up to the job
    unsigned depth_of(uint32_t mark) const;   // as the runner's depth was for it
    void follow_fence();
    void lift_fence();
    void release();   // the hold, and a loaded job's wait
    bool step_running() const;
    uint32_t standing() const;   // the line the job stands before, else the machine's
    // from the line paused before, else the machine's; the console's outermost is the job's
    unsigned shown_chain(uint32_t *out);
    static unsigned call_of(uint32_t mark) { return mark >> 24; }
    static unsigned line_of(uint32_t mark) { return mark & 0xFFFFFF; }
    uint32_t mark_of(unsigned level, unsigned line) const
    {
        return (runner->entered(level) & 0xFF) << 24 | line;
    }
    int file_of(uint32_t mark) const;
    int frame_of(uint32_t mark) const;
    std::string file_line(int segment, unsigned line) const;
    void forget();
    void reset_run_state();
    void end_job();
    void halt(int reason);
    void publish_state() const;

    Macros files;
    script::Source source;
    script::Library library;
    script::Runner *runner= nullptr;
    StreamOutput *reply= nullptr;       // caller waiting for ok/error
    char name[script::Source::MAX_PATH];   // what runs, for messages
    unsigned played= 0;
    uint32_t stale_executed= 0;
    uint32_t breakpoints[MAX_BREAKPOINTS]{};
    uint8_t n_breakpoints= 0;
    // the calls by number, a mark's top byte; 0 is the job
    struct Call {
        uint32_t entered;   // the runner's number for it
        int8_t segment;
        uint32_t from;      // mark of the calling line, 0: the console
    };
    static const unsigned CALLS = 32;   // more than the motion queue can hold at once
    Call calls[CALLS];
    uint32_t stop_after= 0;             // the queue mark the refused line was written before
    uint32_t stop_mark= 0;
    bool trace= false;
    static const unsigned EVERY = ~0u;
    struct Stepper {
        unsigned stop_depth= 0;                        // pause before a line at most this deep
        SourceLine held{};                             // the line paused before
        bool fencing= false;                           // asked the conveyor for a fence
    };
    Stepper stepper;
    bool holding() const { return stepper.held.mark != 0; }
    bool stops_before(unsigned depth) const { return depth <= stepper.stop_depth; }
    bool waiting= false;
    bool nested= false;                 // a sub runs on the job
    bool ending= false;                 // the job is read to its end, the machine finishes it
    // JOB holds the job, a sub called on top of it still runs; ALL holds everything
    enum Pause : uint8_t { NONE, JOB, ALL };
    Pause pause= NONE;
    bool pause_asked= false;
    bool stopping= false;
    mutable uint8_t last_job_flags= 0xFF;
    mutable std::atomic<uint8_t> published_host_state{0};
    SourceLine line_buf{};
    struct Buffered {
        std::string text;
        StreamOutput *stream;
    };
    static const unsigned BUFFER_LIMIT = 32;
    Buffered buffered[BUFFER_LIMIT];
    uint8_t buffered_at= 0, buffered_n= 0;
    void pop_buffered()
    {
        std::string().swap(buffered[buffered_at].text);
        buffered_at= (buffered_at + 1) % BUFFER_LIMIT;
        buffered_n--;
    }
    bool run_buffered();
    bool run_rest();
    void do_cleanup();
    enum class EvalResult : uint8_t { SENT, WAIT, FAILED };
    EvalResult eval_and_submit(const std::string &line, uint32_t mark, bool no_smooth,
                               const gcode::ParamStore *store);
    EvalResult eval_announce(const std::string &s, size_t j, uint32_t mark, bool sub1,
                             const gcode::ParamStore *ps);
    bool parse_and_plan(const std::string &s, size_t i, uint32_t mark, bool no_smooth,
                        const gcode::ParamStore *ps, gcode::Plan &plan, EvalResult &early);
    EvalResult run_plan(gcode::Plan &p, size_t from);
    bool parameter_statement(const char *p);
    bool expand_announce(const std::string &line, size_t from, const gcode::ParamStore *store,
                         std::string &out);
    std::atomic<bool> halt_cleanup{false};
    uint8_t modal_motion= 0;
    uint8_t modal_cycle= 0;
    float cycle_initial= 0;
    struct Rest {
        gcode::Plan plan;
        size_t from= 0;
        bool active= false;
        bool for_drain= false;
        void save(const gcode::Plan &p, size_t at, bool drain = false)
        {
            if(&plan != &p) plan= p;
            from= at;
            active= true;
            for_drain= drain;
        }
        void clear()
        {
            active= false;
            from= 0;
            for_drain= false;
        }
    };
    Rest full_rest{};   // mid-plan line waiting for room or drain (may be inside a remap sub)
    Rest remap_rest{};  // outer line waiting for a remap sub to finish
    char remap_sub[16]= {};
    uint8_t remap_block= 0;
    bool remap_pending= false;
    void resume_rest(Rest &r);
    bool remap_ok= true;
    char operator_msg[80]= {};     // active pause prompt (set atomically with pause)
    char pending_pause_msg[80]= {}; // inline comment on M0/M1/M600 awaiting drain
    Parameters params;
};

extern Program program;
