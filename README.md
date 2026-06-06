# Servo Motor Control Design

**Unit:** EGB345: Control & Dynamic Systems, QUT  
**Language:** MATLAB  
**Topic:** Proportional gain design, root locus, lead compensator, pole sensitivity analysis  

MATLAB scripts for modelling and designing a closed-loop controller for a DC servo motor system. Covers proportional gain selection, root locus analysis, lead compensator design, and robustness testing under model mismatch.

---

## System Model

The open-loop plant is a second-order servo system:

```
         Km
G(s) = ──────────
        s(s + α)
```

Parameters identified from a prior system identification lab:
- `Km = 6.334` (motor gain constant)
- `α = 5.130` (damping/back-EMF pole)

---

## What's in `servocontrol.m`

The script is structured as a series of MATLAB sections (`%%`), each addressing a design task:

| Section | Content |
|---------|---------|
| **Task 1** | Open-loop step response; closed-loop step response for K = 1 and K = 2.183 |
| **Gain comparison** | Overlay plot of overdamped (K = 0.22), designed (K = 2.18), and underdamped (K = 4.37) responses |
| **Root locus (fast pole)** | Root locus with extra pole at β = 10α; damping ratio line for 5% overshoot (ζ = 0.69) |
| **Root locus (slow pole)** | Root locus with extra pole at β = 2α |
| **Task 3 step responses** | Closed-loop step responses for fast-pole and slow-pole systems at their respective design gains |
| **Mismatch analysis** | 6 cross-validation cases — apply each designed gain to the "wrong" plant to quantify sensitivity |
| **Task 4 — Lead compensator** | Pole-zero cancellation lead compensator design; target: halve settling time relative to Task 1 |

---

## Design Approach

**Proportional gain (Task 1):**  
Target overshoot ≤ 5% → ζ = 0.69 → θ = 46.4°. Gain K = 2.183 chosen via root locus to place closed-loop poles on the ζ = 0.69 damping line.

**Extra pole robustness (Task 3):**  
A third pole (β = 10α fast, β = 2α slow) was added to test whether the Task 1 gain still meets spec. A new gain was designed for each case. The 6 mismatch cross-tests measure how much performance degrades when gains are misapplied between plant models.

**Lead compensator (Task 4):**  
Zero placed at s = −α (pole-zero cancellation of the dominant plant pole), compensator pole at s = −10, gain K = 8.18 selected to maintain ζ = 0.69 at roughly half the original settling time.

---

## Requirements

- MATLAB R2020a or later
- Control System Toolbox (for `tf`, `feedback`, `step`, `rlocus`, `stepinfo`, `sgrid`)

Run by opening `servocontrol.m` in MATLAB and executing sections individually with Ctrl+Enter, or running the full script.

