// What the job is doing, as one word the controls and the program view go by, from the heads
// the machine pushes.
export const RUN = { NONE: 'none', READY: 'ready', RUNNING: 'running', HELD: 'held',
                     SUSPENDED: 'suspended', FINISHED: 'finished', STOPPED: 'stopped',
                     HALTED: 'halted' };

export function runOf(j) {
  // a macro alone, without a job running, holds and pauses as one
  const jobRunning = j.known && j.phase !== 'idle' && j.phase !== 'loaded';
  const stack = j.stack;
  const phase = stack.length && !jobRunning ? stack[stack.length - 1].phase
              : j.known ? j.phase : '';
  if (phase === 'run') return RUN.RUNNING;
  if (phase === 'hold') return RUN.HELD;
  if (phase === 'pause') return RUN.SUSPENDED;
  if (!j.known) return RUN.NONE;
  if (j.outcome === 'done') return RUN.FINISHED;
  if (j.outcome === 'stopped') return RUN.STOPPED;
  if (j.outcome === 'halted') return RUN.HALTED;
  return RUN.READY;
}

export const active = r => r === RUN.RUNNING || r === RUN.HELD || r === RUN.SUSPENDED;
