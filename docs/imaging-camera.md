# OpenKit imaging camera

Use the Arducam **B0459-1** with its supplied **3.9 mm f/2.8 M12 manual-focus lens**. The IMX477 module exposes a 4056 × 3040 YUY2 stream at 10 fps over USB 3. Use that mode for the full sensor area. The manufacturer lists a maximum of 1280 × 720 on USB 2. [Camera sources](../REFERENCES.md)

## Fit and focus

The 34 mm square stack loads from above into a 34.8 mm pocket. Its lens points down through the Ø26 mm opening. The drawing shows four corner holes on a 28 × 28 mm pattern. Install four M1.6 × 25 mm through bolts in the Ø2.4 mm printed holes, with nylon washers under the heads and nuts, and tighten gently. The PCB hole diameter is estimated at approximately 2 mm from the drawing, which provides the basis for choosing M1.6. Orient the rear-facing USB-C receptacle toward the front (`−Y`) relief. Plug in from above and tie the cable to the spine with slack at the plug.

The PCB seat is 189 mm above the carrier underside datum. The drawing gives approximately 23 mm from the PCB face to the lens front, putting the lens front at about 166 mm above the datum. Use that face for a ruler measurement. The 16 mm dish envelope extends from its 1 mm seat to 17 mm above the datum, giving roughly 149 mm to the lid and 165 mm to the dish bottom. The lens principal plane location is unpublished. The optical estimate and simulator use the lens front position as a proxy.

| Plane | Nominal distance | Ideal full-frame field | Pixels/mm | Margin per shortest edge, centered Ø100 mm |
| --- | ---: | ---: | ---: | ---: |
| Highest lid | 149 mm | 234 × 176 mm | 17.3 | 38 mm |
| Nominal focus | 157 mm | 247 × 185 mm | 16.4 | 42 mm |
| Dish bottom | 165 mm | 259 × 194 mm | 15.6 | 47 mm |

The 1.55 µm pixel pitch gives a 6.287 × 4.712 mm sensor. For nominal focus distance `s = 157 mm` and focal length `f = 3.9 mm`, the thin-lens image distance is `v = f × s / (s − f) ≈ 4.00 mm`. The field angles are about 76.3° horizontal and 61.0° vertical (`2 × atan(sensor dimension / (2 × v))`), close to the vendor's 75° × 60°. Field width or height at distance `d` is `d × sensor dimension / v`. The nominal scale is `v / (d × pixel pitch)`.

At f/2.8, the geometric depth of field is **150–164 mm** with a one-pixel circle of confusion and **144–172 mm** with two pixels. These limits use `s / (1 ± N × c × (s − f) / f²)`, where `N` is the f-number and `c` is the allowed blur diameter on the sensor. The two-pixel estimate spans the modeled dish height. Actual sharpness also depends on the lens, diffraction, the dish lid and the backlight.

The stock lens arrives set for distant subjects (the vendor lists 2.3 m to infinity). The thin-lens model calls for about 0.10 mm of outward lens travel from infinity, roughly one fifth of a turn on the M12 × 0.5 thread. Set focus by viewing a target at the sample plane and use the calculated travel as a starting estimate.

## Camera cost and bench acceptance

Arducam listed the module and stock lens at **US$149.99** on 2026-12-08. Compared with the earlier OpenKit BOM’s US$34.99–58.99 camera allowance, that adds **US$91–115 per kit** for the camera, before tax, shipping and any difference in mounting hardware or extrusion cost. Use this range for the owner's BOM review. [Price sources](../REFERENCES.md)

1. Test-print the gantry. Verify the board drops into the pocket, all four bolts pass freely, the washers bear on clear corner areas, and the lens turns freely. Check that the cable plug, bend and strain relief clear the gantry and moving arm.
2. Connect to a USB 3 host port and confirm the 4056 × 3040 mode. Refocus at the actual sample plane with a grid or resolution target. Confirm the lens holds focus across the dish, including at the edge, and check the lid plane if it needs to be sharp.
3. Seat a Ø100 mm test target and check the full rim, including after repeated placements. Check distortion, reflections and backlight coverage with the real dish. The specified backlight pocket accepts a panel up to 99 mm square, so coverage of a 100 mm lid rim needs a physical check.
