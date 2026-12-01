# Joint angle meter

Reads joint angles off the leg through a webcam, for the calibration sweep in
`docs/kinematics.md` section 8.

    cd tools
    python3 -m http.server 8000

then open <http://localhost:8000/angle-meter/>.

It has to be served, not opened as a file. Camera access needs a secure
context, and `file://` is not one; `localhost` is.

## Markers

| Colour | Goes on |
|--------|---------|
| green  | hip pitch axis |
| yellow | knee axis |
| blue   | foot |

So green to yellow is the thigh, yellow to blue is the shank.

## Use

1. Start the camera and point it square at the leg plane.
2. Open "marker tuning" and click "pick" next to each colour, then click that
   dot in the video. Widen the tolerance until it tracks without grabbing
   anything else. The pixel counts at the bottom say how well each is seen.
3. Set the vertical reference: "Set by drawing a line", then drag along
   something you know is upright. Only the absolute angles need this.
4. Wait for "steady", then copy the `pt <angle>` line straight into the
   calibration sketch's serial monitor.

## What each number is

- **thigh** and **shank**, measured from straight down. Absolute, so they
  depend on the vertical reference being right.
- **t3**, the knee, as shank minus thigh. A difference of two angles, so
  camera roll cancels out of it completely and the vertical reference does not
  matter. This is the one to use for the knee.
- **hip to foot**, green to blue. Useful for the hip roll from a front view,
  where the thigh and shank are foreshortened but the whole leg is not.

Tick "forward is left" if the robot faces left in frame, so that positive
still means forward.

## Accuracy

Centroid error against a synthetic frame is under a pixel, and the angles come
out within 0.03 degrees of truth. The real limits are elsewhere: the camera
being square to the leg plane, and how precisely the stickers sit on the joint
centres. Fifteen degrees of camera misalignment costs about one degree; thirty
costs four. A sticker offset from the joint centre is a constant error in that
link's angle and does not average out.


## Automatic calibration

The phone cannot reach the Arduino, so `tools/serve.py` bridges them: the
browser decides what to command and what it measured, and the server relays the
lines over USB. Run it with PlatformIO's interpreter, which already has
pyserial:

    ~/.platformio/penv/bin/python tools/serve.py

Close any `pio device monitor` first, since only one process can hold the port.
Opening it resets the Mega, so the server does that once at startup and holds
it.

Press Connect Arduino, choose a channel and a sweep, press Start. For each
point it commands a pulse, waits the settle time, waits again for the readout
to actually stop moving, then records the angle. The browser keeps the data and
does the fit, so the firmware's ten-point buffer is not a limit and a sweep can
be as long as you like.

Sweeping the knee holds channel 1 driven throughout, because the belt couples
the two: a thigh that sags mid-sweep would look like knee nonlinearity.

### How many points is worth it

More points beat down *random* error and do nothing at all about
*systematic* error. Simulated against a known line with 0.4 degrees of
measurement noise, the error in the fitted zero:

| Points | Random noise only | With 0.8 deg of systematic error |
|---|---|---|
| 9 | 0.21 deg | 0.48 deg |
| 25 | 0.13 deg | 0.51 deg |
| 50 | 0.11 deg | 0.54 deg |
| 100 | 0.08 deg | 0.52 deg |
| 400 | 0.04 deg | 0.53 deg |

The left column is the usual one over root n. The right column does not move.
Four hundred points converge beautifully onto the wrong line.

So 25 to 40 points per pass is the sensible range, five to ten minutes of
sweeping. Past that the random part is already below the servo's own 0.27
degree dead band and nothing else is listening.

### What the automation is actually for

Not averaging for longer. Three things that are impractical by hand:

- **Both directions.** The up and down passes are fitted separately and the gap
  between them at mid-sweep is lost motion: the joint sits somewhere different
  for the same command depending on which way it arrived. Belt and gearbox both
  contribute. Nothing about a one-directional sweep can reveal it.
- **The residual plot.** Scatter means random, and more points will help. A
  curve, or a clean split between the two passes, means systematic, and more
  points will not. That picture is the whole diagnosis.
- **Repeating the sweep.** Run it twice. If the residuals land in the same
  places, the error is systematic and lives in the rig or the linkage. If they
  land differently, it is noise.

Likely systematic contributors, none of which averaging touches: the camera not
being exactly square to the leg plane, which compresses measured angles; a
marker sitting a millimetre or two off the joint centre; and the linkage not
being quite as linear as the model assumes.

### Results are kept between sweeps

Each finished sweep is stored in the browser under its channel number, so the
twelve of them accumulate rather than each one replacing the last. They survive
a reload and the phone going to sleep.

They do not survive the browser's site data being cleared, and they live on
whichever device ran the sweeps. So copy them out when the set is done: the
stored results panel renders the whole `ServoCal cal[16]` array ready to paste,
and the raw points too.

Note the Mega has none of this. The sweep keeps its data in the browser rather
than spending the firmware's ten-point buffer, so `dump` on the calibration
sketch shows only what was recorded by hand with `pt`.
