/** The pause button. Everything that moves asks `motion.paused` and listens for `change`. */
const listeners = new Set();
export const motion = {
  paused: false,
  pause(on) { this.paused = on; listeners.forEach((f) => f()); },
  onchange(f) { listeners.add(f); },
};
