# dc-servo-control-matlab

Closed-loop controller design for a DC servo motor system, modelled and validated in MATLAB. Covers proportional gain selection, robustness testing across plant variants, and lead compensator design - with the compensator achieving roughly half the settling time of the baseline proportional controller.

## What was built

Starting from a second-order plant model (parameters identified from a prior system identification lab), the work progressed through four stages:

**Proportional gain design**
Gain selected via root locus to meet a 5% overshoot specification. The root locus was used to place closed-loop poles on the required damping line, giving a gain of K = 2.183. Step responses were plotted for overdamped, designed, and underdamped gain values to validate the selection.

**Extra pole robustness**
A third pole was introduced at two locations - one fast (10x the plant's natural pole) and one slow (2x). A new gain was designed for each variant. Six cross-validation cases then applied each gain to the wrong plant to quantify how sensitive performance is to model mismatch.

**Lead compensator**
A lead compensator was designed targeting half the settling time of the Task 1 controller while maintaining the same overshoot spec. The compensator zero was placed to cancel the dominant plant pole, with the compensator pole and gain selected via root locus. The resulting closed-loop response met both targets.

## Requirements

- MATLAB R2020a or later
- Control System Toolbox

Run `servocontrol.m` section by section with Ctrl+Enter, or execute the full script.
