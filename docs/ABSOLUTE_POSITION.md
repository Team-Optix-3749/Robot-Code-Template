# Two absolute encoders and CRT

Use `utils/AbsolutePositionResolver` when two absolute encoders with different rational gear relationships encode one mechanism's multi-turn position. It is not tied to one elevator, gear pair or encoder vendor.

## Configuration and measurement model

For each encoder:

```text
reading = wrap(direction * mechanismRotations * numerator/denominator + offsetRotations)
```

- `numerator/denominator`: **encoder rotations per mechanism rotation**, exact positive integers. Do not invert this relationship or approximate a known rational with decimal rounding.
- `direction`: `+1` or `-1`.
- `offsetRotations`: sensor reading at mechanism zero, in turns, after the chosen polarity convention above.
- `toleranceRotations`: allowed sensor phase error, positive and less than 0.25 turns. Choose it from actual encoder accuracy, gearing compliance and time skew—not just numerical precision.
- Mechanism travel: inclusive minimum/maximum in mechanism rotations; can include negative positions.

Example:

```java
var resolver = new AbsolutePositionResolver(
    new AbsolutePositionResolver.Encoder(1, 1, 1, 0.0, 0.001),
    new AbsolutePositionResolver.Encoder(9, 10, -1, 0.13, 0.001),
    0.0,
    9.8);
var result = resolver.resolve(firstAbsoluteTurns, secondAbsoluteTurns);
if (result.valid()) {
  // Check health, aligned timestamps, stationarity and units BEFORE establishing a reference.
  boolean accepted = Robot.elevator.seedReconstructedPosition(
      Meters.of(result.positionRotations() * metersPerMechanismRotation));
  // Log/handle accepted == false; this method is disabled-only and requires healthy feedback.
} else {
  // Stay unreferenced (or apply a deliberately reviewed existing-reference policy).
  // Log result.status(); never replace a failure with position 0.
}
```

A state-changing reference action belongs to a deliberate initialization/bring-up flow. **Do not automatically reseed a moving relative encoder each time a new solution appears.** The helper does not write hardware or choose when a subsystem may accept a reference.

Invalid gear/direction/tolerance/range configuration throws `IllegalArgumentException` during construction; it is a programming/configuration fault, not a sensor observation. Search size and extreme coordinates are bounded to avoid unbounded loops and loss of floating-point phase precision; tolerances below reliable numerical resolution for the configured range are rejected. Normal sensor failures return explicit result statuses:

| Status | Meaning |
| --- | --- |
| `VALID` | Exactly one compatible connected position interval within allowed travel |
| `AMBIGUOUS` | Multiple compatible intervals; no position returned |
| `INCONSISTENT` | No position satisfies both sensor tolerance bands and allowed travel |
| `INVALID_INPUT` | Non-finite measurement |

Invalid results contain `NaN` position/residuals, never zero. Valid results include both wrapped sensor residuals, a candidate count and the compatible interval's half-width (`uncertaintyRotations`). Log these along with connection state and timestamp skew. One compatible interval does not guarantee useful accuracy: reject a result whose physical-position uncertainty is too large for the mechanism.

## Why not simply round noisy CRT residues?

`ChineseRemainder` separately implements exact generalized integer CRT with `BigInteger`, normalized residues, noncoprime consistency checks and an explicit empty result for inconsistent congruences. It is useful when the input really is integer congruences.

Absolute encoder readings are continuous and noisy. Rounding them to integers near a phase wrap can select the wrong revolution. `AbsolutePositionResolver` instead enumerates permissible phase intervals and intersects both sensors' bands with physical travel. Wrap crossings and negative positions are handled in the unwrapped interval search. The chosen estimate is the midpoint of the unique compatible interval; it is not a statistical filter or a promise of exact position.

## Repetition and ambiguity

The exact combined repetition period is the smallest positive mechanism motion that produces an integer number of revolutions at **both** sensors. It is derived using rational arithmetic, not a product of decimal gear ratios:

- Ratios **1 and 9/10** repeat after **10 mechanism turns**.
- Ratios **1 and 2** repeat after **1 mechanism turn**; the second sensor does not make multi-turn reconstruction unique.

`repetitionPeriodRotations()` exposes that period. `rangeIsUnique()` only says the configured travel is shorter than one exact period. It is **not a noise-aware uniqueness guarantee**: very similar ratios and broad tolerance bands can still admit adjacent candidates within that travel. The resolver checks candidate uniqueness every time.

## Hardware acceptance

1. Verify numerator/denominator and zero against drawings and measured full travel.
2. Sample both sensors while stationary at known points, including near phase wrap and travel boundaries.
3. Sweep the travel in both directions, logging reconstructed error, residuals and ambiguity.
4. Test offsets/direction explicitly; a self-consistent but mechanically wrong calibration is possible.
5. Verify connection/validity signals. Reject stale or excessive-skew pairs before resolution. If maximum speed is known, include worst-case phase error from the measured time skew in the tolerance budget or interpolate synchronized samples.
6. Disconnect either sensor, simulate invalid values, and verify no assumed-zero or unexpected reseed.
7. Power cycle at several positions and verify the reference can be established without motion.
8. Confirm that mechanical backlash, shaft slip or a jumped gear causes a detectable residual/consistency fault—or add independent checks if it does not.

The pure tests cover rational periods, offsets/polarity, negative travel, wraps, small noise, repeated/nearby ambiguity, inconsistency, invalid configuration and integer overflow. They do not establish physical encoder accuracy or calibration.
