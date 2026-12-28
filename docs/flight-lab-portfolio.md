## Flight Lab · Tactical Radar and C++ Sensor Tracking

[![Flight Lab radar view with cyan and orange flight trails, live telemetry, and sensor tuning controls](PUBLIC_DEMO_URL/replay/preview.jpg)](PUBLIC_DEMO_URL/)

**[Open the interactive demo ↗](PUBLIC_DEMO_URL/)**

Press **Play** to launch from the center rings. The target weaves left and right, climbs and dives as it approaches the launch point. Switch between chase, orbit and sensor views. The radar view plots both scripted paths, the line of sight, range, closing velocity, and the simulated contact event.

Open **HW & SIM Params** to change camera timing. Watch the cyan detection box lag behind the orange reference cage. The 160° overlay uses a circular field of view. The bundled 30 FPS and 33 ms settings are simulated.

Select **Draw Path** to place your own waypoints on the 3D grid. Change the altitude between clicks, then use **Play Path** to preview the resulting route at a speed you choose.

The embedded C++ tracking core also runs in the browser through WebAssembly on synthetic detections. Scrub to 18.9 seconds and increase **Observation Weight** from **1.0×** to **4.0×** under **HW & SIM Params**. Open **Edge Benchmarks** to see the sensor bench’s position error change from **0.76 m** to **0.67 m**. Select **View Event** to replay the scripted approach and contact.

<!-- Replace PUBLIC_DEMO_URL with the deployed static site URL, without a trailing slash. -->
