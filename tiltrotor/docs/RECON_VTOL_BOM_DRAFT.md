# Recon VTOL airborne BOM draft

**Status:** budget-constrained procurement target, not a purchase list. Prices
are Korean listed prices checked on 2026-09-03; stock and shipping must be
rechecked at ordering. The total intentionally excludes a radio transmitter,
LiPo charger, tools and a ground-station device. Including those items cannot
honestly remain below KRW 1,000,000 with the selected five-motor system.

| Group | Selected initial item | Qty | Budget (KRW) | Status / reason |
|---|---|---:|---:|---|
| Lift + pusher motors | Leopard LC3536-7T 1100 KV | 5 | 270,000 | User-selected candidate, KRW 54,000 each. 11-inch lift props need bench data. |
| ESC | 4S 40 A airplane ESC | 5 | 125,000 | 40 A is above the seller's 34 A peak table value; do not fit 30 A units. |
| Flight controller | Matek H743-WING V3 | 1 | 109,000 | H743, 13 PWM outputs, current sensing and dual camera inputs; current marketplace price, verify seller. |
| GNSS/compass | Matek M10Q-5883 | 1 | 67,000 | Required for autonomous modes. |
| Battery | 4S 8 Ah, >= 55 C LiPo | 1 | 95,000 | 118 Wh nominal; current RCBANK reference price but listed product is out of stock. |
| Propellers | 11-inch lift pair sets + 10-inch pusher | 5 | 60,000 | Budget allowance only. Exact pitch follows bench test. |
| Control servos | metal-gear micro servos | 4 | 48,000 | Aileron L/R, elevator, linked twin rudders. Final torque follows hinge loads. |
| RC receiver | UART ELRS/CRSF receiver | 1 | 30,000 | Vehicle receiver only; transmitter excluded as existing ground equipment. |
| Cameras/recording | fixed forward + downward camera set | 1 | 40,000 | Budget allocation; exact recording method still open. |
| Power/wiring | BEC, capacitor, PDB, wire, connectors | 1 | 50,000 | H743 documentation specifically calls for its bypass capacitor and may need ESC-input capacitors. |
| Airframe | carbon tubes, PETG, screws, bearings, adhesive | 1 | 80,000 | Paired spar tubes, twin booms, legs and print material. |

**Airborne total:** **KRW 974,000**.  The KRW 26,000 residual is only a small
price/shipping allowance; it is not a sufficient contingency. A part price rise,
H743 unavailability, telemetry radio, airspeed sensor, better camera, transmitter
or charger moves the build over budget.

## Why H743-WING rather than a cheap F4

This airframe needs five motor outputs, four servo outputs, autonomous navigation,
two cameras and current monitoring. ArduPilot documents 13 PWM outputs, seven UARTs,
dual switchable camera inputs, integrated current sensing, microSD logging and an
external GPS/compass requirement for autonomous modes on the H743-WING family.
That avoids reducing the design to an F4 memory-limited configuration merely to save
budget. See <https://ardupilot.org/copter/docs/common-matekh743-wing.html>.

## Current price/availability evidence

- The LC3536 candidate is KRW 54,000 each on the RCBANK listing supplied in the
  project discussion: <https://www.rcbank.co.kr/m2/goods/view.php?goodsno=14182>
- RCBANK lists a 4S 8 Ah 55 C pack at KRW 95,000, but that item is currently
  sold out: <https://www.rcbank.co.kr/m2/goods/view.php?goodsno=92301>
- Korean shop listings show the H743-SLIM reference price at KRW 156,000 and
  M10Q-5883 at KRW 67,000; a current H743-WING V3 marketplace listing is lower,
  which is what makes this cap possible but needs seller verification:
  <https://www.rcpower.co.kr/m2/goods/view.php?goodsno=10011486>,
  <https://www.falconshop.co.kr/shop/goods/goods_view.php?category=064013010006&goodsno=100078194>
- RCBANK lists Hobbywing Skywalker 40 A 3--4S ESCs at KRW 25,000 each:
  <https://www.rcbank.co.kr/shop/goods/goods_list.php?category=019002002001>

## Procurement gate

Do not buy from this draft until the following pass together:

1. Measure the actual LC3536 + chosen 11-inch prop thrust/current/temperature at
   the intended hover thrust, not only at full throttle.
2. Verify the chosen FC, battery and every ESC is in stock at the stated price.
3. Re-run mass and CG closure with real weighed items.
4. Confirm radio/charger ownership separately; those ground items are excluded from
   the stated airborne budget rather than hidden inside it.
