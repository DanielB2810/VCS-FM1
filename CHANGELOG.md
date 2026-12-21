# VCS 3 for the FM-1: changelog

## v1.5.1

- New default (init) patch in the spirit of Jean-Michel Jarre's Oxygene: pure, floating and bubbling, with no noise (there is not a single NOISE pin in the patch).
  - Two oscillators: OSC 1 (triangle) plays the key, OSC 2 (sawtooth) plays an octave higher and 6 cents sharp for a slow beating.
  - Resonant low-pass filter with high resonance (RESON 94). CUTOFF 37 with KEY 100 puts the resonance exactly on the note you play when the envelope is closed.
  - Trapezoid in LOOP, about 3 pulses per second (ATTACK 30, ON 45, DECAY 64, OFF 57). Each note has a short attack and a long tail, sweeps the filter open (TRAP to CUT) and glides down like a laser (TRAP to F1 and F2).
  - OSC 3 is a slow LFO of about 0.3 Hz: it makes the filter float and lets the two oscillators drift slightly against each other.
  - Wide stereo ping-pong delay, switched on at start-up (FX LED on, the FX screen stays closed): MIX 45, TIME 28 (about 253 ms, three quarters of the pulse), FDBK 66, TONE 55. Reverb 28, DECAY 55, LEVEL 78.
- The vernier speed is unchanged from v1.5.0.
- Patches saved with v1.1.x and v1.2.x still load (with the delay off, as before). Patches saved with v1.5.0 are not loaded, so that the new start-up patch is heard on the first start.

Build: fm1-base c8e0599, felucca-bsp 18eadad (both flash chips accepted: Puya 0x856014 and UC25HQ80 0xB36014).

## v1.5.0

- Faster vernier dials (2.5 steps per click), dry wooden rattle as the default patch.
