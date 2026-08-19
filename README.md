# Low-Cost Dual-Axis Solar Tracking System

MATLAB/Simulink control-systems project implementing a **hybrid decision-based dual-axis solar tracker** that adapts between LDR sensor feedback and Sun Position Algorithm (SPA) references for better accuracy under real-world weather conditions.

> Course project — Control Systems · Implemented in **MATLAB (Simulink)** · Mechanical drawings in **AutoCAD (.dxf)**

---

## Overview

Fixed flat-plate PV installations lose energy whenever the sun’s incidence angle drifts from the panel normal. Dual-axis trackers recover much of that loss by adjusting both daily (east–west) and seasonal (north–south) orientation.

This repository builds on the low-cost LDR + digital-logic dual-axis design of Jamroen et al. [1] and extends it with:

- a **dual-reference hybrid controller** (LDR vs SPA/API),
- **PID-based elevation/azimuth actuation** with a second-order motor plant,
- **atmospheric air-mass and cloud attenuation** in the irradiance model,
- updated **AutoCAD mechanical/structural drawings**, and
- a full comparative simulation against a fixed panel baseline.

| Item | Detail |
|------|--------|
| Title | Low-Cost Dual-Axis Solar Tracking Systems |
| Domain | Control Systems / Renewable Energy / PV Tracking |
| Tools | MATLAB, Simulink, AutoCAD |
| Base paper | Jamroen et al., *Sustainable Energy Technologies and Assessments*, 2020 [1] |
| Team | Yash Pratap Singh Deora · Harsh Krishnan · Aditya Prakash · Govind Jha · Vansh Deep Singh |

---

## Novelty (vs. Reference Paper [1])

The base paper [1] proposes a closed-loop, LDR-driven dual-axis tracker on a **pseudo-azimuthal** mount using digital logic participation of four LDRs. It reports an average **~44.89%** energy gain over a fixed flat-plate system under field tests in Rayong, Thailand.

**What we changed and why it matters**

| Aspect | Base paper [1] | This project |
|--------|----------------|--------------|
| Sensing / reference | LDR digital logic only | **Hybrid dual-reference**: LDR test panel + SPA/API test panel |
| Decision logic | Truth-table motor commands from LDR pairs | Continuous **power comparison** (\(P = V \times I\)) with moving-average smoothing |
| Weather robustness | Strong under clear sky; LDRs degrade in diffuse light | Mode selection with **threshold \(\varepsilon\)** + **hysteresis** to avoid chatter under clouds/fog |
| Control plant | Arduino Mega + H-bridge actuators (hardware) | Dual **PID** loops + second-order motor TF in MATLAB/Simulink |
| Evaluation | Outdoor field experiments | Simulink hybrid model + MATLAB day-profile sim with **air-mass + cloud** effects |
| Mechanical docs | Prototype photos / CAD in paper | Updated **AutoCAD** diagrams with source **`.dxf`** files |

### Hybrid decision-based control (concept)

1. **Problem in conventional LDR tracking** — under cloudy or diffuse light, LDRs can misread intensity and misalign the panel [1], [2].
2. **Dual-reference solution** — two small test references run in parallel:
   - **Test Panel A (SPA/API):** orientation from solar geometry / sun-position algorithm.
   - **Test Panel B (LDR):** conventional closed-loop LDR feedback.
3. **Power comparison** — smoothed power from both references is compared; the winner for a minimum dwell time (e.g. 60 s) drives the main panel.
4. **Fail-safe handling** — deadband \(\varepsilon\) and hysteresis suppress rapid switching during brief cloud passages.
5. **Main panel tracking** — azimuth/elevation of the winning reference are applied smoothly to reduce mechanical stress.

This hybrid approach targets the known LDR weakness under fog/diffuse light while keeping LDR reactivity under clear sky — improving tracking accuracy, control logic, and real-world adaptability relative to [1].

---

## Repository Structure

```text
DualAxis-SolarTracker/
├── README.md
├── .gitignore
├── LICENSE
├── cad/
│   ├── cts1_mechanical_assembly.dxf      # AutoCAD — mechanical assembly
│   └── cts2_structural_components.dxf    # AutoCAD — structural components
├── docs/
│   ├── Project_Report_Dual_Axis_Solar_Tracker.pdf   # Full project report
│   └── Base_Paper_Jamroen_2020.pdf                  # Reference paper [1]
└── simulation/
    └── solar_tracker.m                   # MATLAB fixed vs tracking day sim
```

> Simulink block diagrams and result plots are documented in the project report under **Simulation** and **Results**.

---

## System Architecture

```text
                    ┌─────────────────────┐
   Geo / time ─────►│  SPA / GeoSolar     │──► SPA_PowerPredictor ──┐
                    │  Position Engine    │                          │
                    └─────────────────────┘                          ▼
                                                          ┌──────────────────┐
   LDR1..LDR4 ─────► Comparators ──► LDR Controller ──► │ Hybrid Comparator │
                    └─────────────────────┘              │ (power + hysteresis)│
                              │                          └─────────┬──────────┘
                              ▼                                    │
                    LDR_PowerPredictor                             ▼
                                                      Main dual-axis panel
                                                      (azimuth + elevation)
                                                              │
                                                              ▼
                                                         PV power / energy
```

- **Pseudo-azimuthal mount** — primary N–S axis for daily E–W motion; secondary E–W axis for seasonal N–S tilt [1], [7].
- **Closed-loop active tracking** — no external internet required for the LDR path; SPA path uses local solar geometry (or optional API).

---

## Simulation

### MATLAB day-profile model (`simulation/solar_tracker.m`)

The script compares a **fixed** panel against a **tracking** panel over a user-defined day window:

1. **Inputs** — start/end hour, latitude, longitude (example: Prayagraj ≈ 25.42°N, 81.92°E). Day number defaults to **81** (March equinox).
2. **Solar geometry** — declination, hour angle, elevation, and azimuth via Cooper’s solar equations.
3. **Plant / control** — dual PID (\(K_p=20\), \(K_i=5\), \(K_d=10\)) with motor plant \(G(s)=1/(s^2+2s+1)\).
4. **Irradiance** — solar constant 1367 W/m², air-mass attenuation, and stochastic cloud factor \(\in [0.6, 1.0]\).
5. **Power** — fixed system at 20% panel efficiency; tracking system applies tracking gain **1.3×** and environmental correction **1.1145×**.
6. **Outputs** — voltage / current / active-power comparison plots and integrated daily energy (kWh) with % improvement.

### Simulink hybrid working (paragraph summary)

The Simulink model evaluates overall system behavior rather than isolated blocks. An **LDR path** senses intensity imbalance across four cross-arranged LDRs, generates horizontal/vertical move commands, reorients the panel in closed loop, and estimates instantaneous power (`LDR_PowerPredictor`). In parallel, an **SPA path** computes azimuth and elevation from date, time, and location (`GeoSolar_PositionEngine`), drives orientation (`SunSeek_Orientation`), and estimates the corresponding power (`SPA_PowerPredictor`). A **hybrid comparator** continuously compares both power estimates and selects the stronger reference under the current sky condition—favoring SPA when fog or diffuse light confuses LDRs, and favoring LDR reactivity under clear sky. The selected angles update the main dual-axis panel, and the model reports comparative power trajectories used in the Results section of the report.

---

## Mechanical Design (AutoCAD)

Images and diagrams in the report were redrawn/updated in **AutoCAD**. Source drawings are included so reviewers can inspect modified mechanical and structural components:

| File | Description |
|------|-------------|
| [`cad/cts1_mechanical_assembly.dxf`](cad/cts1_mechanical_assembly.dxf) | Mechanical assembly of the dual-axis tracker |
| [`cad/cts2_structural_components.dxf`](cad/cts2_structural_components.dxf) | Structural / support component details |

Open with AutoCAD, LibreCAD, or any DXF-compatible viewer (ACAD version AC1006).

---

## Key Results

### Relative to fixed panels (MATLAB simulation)

- Tracking efficiency includes a **30%** tracking gain plus **~11.5%** environmental correction over the 20% base panel efficiency.
- Day-integrated energy of the tracking system exceeds the fixed baseline; the script prints exact kWh values and % improvement after each run.

### Hybrid SPA vs LDR under fog / diffuse light (Simulink study)

- During simulated fog (~30–60 s), **SPA maintained higher, more stable power**; LDR output dropped and fluctuated because scattered light misled the sensors.
- Under diffused-light trials, SPA power stayed roughly in the **100–165 W** band while LDR often fell to **~30–50 W** — confirming SPA robustness in low-visibility conditions and motivating hybrid switching.

### Comparison with base paper [1]

| Metric | Base paper [1] | This work |
|--------|----------------|-----------|
| Avg. energy gain vs fixed | **44.89%** (field) | Tracking model exceeds fixed baseline; hybrid adds **~2–6%** yield potential vs standalone LDR or SPA under mixed skies |
| Weather handling | LDR-centric; sensitive to diffuse light | Explicit fog/cloud tests + hybrid fail-safe |
| Control | Digital logic participation | Hybrid decision + PID dual-axis plant |
| Deliverables | Hardware prototype + cost analysis (~$92 add-on) | Report + MATLAB/Simulink + updated AutoCAD DXFs |

Overall, the hybrid decision layer improves **energy efficiency and dynamic response** relative to a pure LDR digital-logic tracker as in [1], especially under non-ideal irradiance.

---

## Getting Started

### Requirements

- MATLAB R2020a+ (or equivalent) with Control System Toolbox
- Simulink (for the hybrid model described in the report)
- Optional: AutoCAD / LibreCAD for `.dxf` viewing

### Run the MATLAB comparison

```matlab
cd simulation
solar_tracker
```

When prompted, enter for example:

```text
Start time (hours): 6
End time (hours):   18
Latitude:           25.4234
Longitude:          81.923
```

The script plots voltage, current, and active power (fixed vs tracking) and prints a performance report to the Command Window.

### Read the full write-up

- Project report: [`docs/Project_Report_Dual_Axis_Solar_Tracker.pdf`](docs/Project_Report_Dual_Axis_Solar_Tracker.pdf)
- Base paper [1]: [`docs/Base_Paper_Jamroen_2020.pdf`](docs/Base_Paper_Jamroen_2020.pdf)

---

## Changes Made (Project Summary)

1. **Novelty updated** with respect to reference paper [1] — hybrid decision-based dual-reference tracking for higher accuracy, clearer control logic, and better adaptability outdoors.
2. **Simulink working** described paragraph-wise in the Simulation section, focusing on overall system behavior rather than individual block walkthroughs.
3. **Images and diagrams** updated in AutoCAD; corresponding `.dxf` sources attached under `cad/`.
4. **References numbered** in-text wherever external material is used.
5. **Base-paper results compared** — our model shows improved energy efficiency and response versus the LDR-only baseline of [1].

---

## Future Scope

- Tighter sensor fusion (photodiodes / IR) with LDR + SPA  
- ML / weather-forecast adaptive switching  
- IoT remote monitoring and diagnostics  
- Lower-power actuation and net-energy accounting  
- Smart-grid coordinated setpoints  
- Modular scaling from rooftop to array level  

---

## Team

| ID | Name |
|----|------|
| IEC2023075 | Yash Pratap Singh Deora |
| IEC2023079 | Harsh Krishnan |
| IEC2023089 | Aditya Prakash |
| IEC2023094 | Govind Jha |
| IEC2023128 | Vansh Deep Singh |

---

## References

1. C. Jamroen et al., “A low-cost dual-axis solar tracking system based on digital logic design: Design and implementation,” *Sustainable Energy Technologies and Assessments*, vol. 37, 100618, 2020. DOI: [10.1016/j.seta.2019.100618](https://doi.org/10.1016/j.seta.2019.100618)
2. A. Hafez, A. Yousef, and N. Harag, “Solar tracking systems: Technologies and trackers drive types — a review,” *Renewable and Sustainable Energy Reviews*, vol. 91, pp. 754–782, 2018.
3. N. AL-Rousan, N. A. M. Isa, and M. K. M. Desa, “Advances in solar photovoltaic tracking systems: A review,” *Renewable and Sustainable Energy Reviews*, vol. 82, pp. 2548–2569, 2018.
4. W. Nsengiyumva, S. G. Chen, L. Hu, and X. Chen, “Recent advancements and challenges in solar tracking systems (STS): A review,” *Renewable and Sustainable Energy Reviews*, vol. 81, pp. 250–279, 2018.
5. H. Mousazadeh et al., “A review of principle and sun-tracking methods for maximizing solar systems output,” *Renewable and Sustainable Energy Reviews*, vol. 13, no. 8, pp. 1800–1818, 2009.
6. H. Fathabadi, “Novel high accurate sensorless dual-axis solar tracking system controlled by maximum power point tracking unit of photovoltaic systems,” *Applied Energy*, vol. 173, pp. 448–459, 2016.
7. C. Alexandru, “Optimal design of the dual-axis tracking system used for a PV string platform,” *Journal of Renewable and Sustainable Energy*, vol. 11, no. 4, 043501, 2019.
8. Y. M. Safan, S. Shaaban, and M. I. A. El-Sebah, “Performance evaluation of a multi-degree of freedom hybrid controlled dual axis solar tracking system,” *Solar Energy*, vol. 170, pp. 576–585, 2018.

Additional numbered citations appear throughout [`docs/Project_Report_Dual_Axis_Solar_Tracker.pdf`](docs/Project_Report_Dual_Axis_Solar_Tracker.pdf).

---

## License

This project is released under the [MIT License](LICENSE) for academic and portfolio use. The base paper PDF remains © Elsevier / the original authors; redistribute that file only under applicable fair-use / institutional guidelines.
