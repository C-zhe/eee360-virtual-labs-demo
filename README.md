# EEE 360 Virtual Labs

Interactive circuits and electrical-machines labs built for Arizona State University's EEE 360 course. This public portfolio demo includes the MATLAB apps and simulation models for Labs 1-18 and visual previews for Labs 1-12. Course manuals, assignments, and answer keys are not included.

## See the labs

Each **GIF** introduces the lab and shows how students interact with the app. Each **PNG** shows the **fully connected circuit** for the setup pictured. The PNG is one valid wiring layout, not the only way to route the wires.

| Lab | Introduction | Fully connected circuit |
| --- | --- | --- |
| 01 · Introduction | [GIF](media/Lab01_Introduction.gif) | [PNG](media/Lab01_Introduction.png) |
| 02 · The Wattmeter | [GIF](media/Lab02_The_Wattmeter_v4.gif) | [PNG](media/Lab02_The_Wattmeter_v4.png) |
| 03 · Power Factor | [GIF](media/Lab03_Power_Factor.gif) | [PNG](media/Lab03_Power_Factor.png) |
| 04 · Three Phase Circuits | [GIF](media/Lab04_Three_Phase_Circuits.gif) | [PNG](media/Lab04_Three_Phase_Circuits.png) |
| 05 · Three Phase Power | [GIF](media/Lab05_Three_Phase_Power.gif) | [PNG](media/Lab05_Three_Phase_Power.png) |
| 06 · Two Wattmeter Method | [GIF](media/Lab06_Two_Wattmeter_Method.gif) | [PNG](media/Lab06_Two_Wattmeter_Method.png) |
| 07 · Ferromagnetic Core | [GIF](media/Lab07_Ferromagnetic_Core.gif) | [PNG](media/Lab07_Ferromagnetic_Core.png) |
| 08 · Transformer Equivalent Circuit | [GIF](media/Lab08_Transformer_Equivalent_Circuit.gif) | [PNG](media/Lab08_Transformer_Equivalent_Circuit.png) |
| 09 · The Autotransformer | [GIF](media/Lab09_The_Autotransformer.gif) | [PNG](media/Lab09_The_Autotransformer.png) |
| 10 · Alternator Under Load | [GIF](media/Lab10_Alternator_Under_Load.gif) | [PNG](media/Lab10_Alternator_Under_Load.png) |
| 11 · Alternator Synchronization | [GIF](media/Lab11_Alternator_Synchronization.gif) | [PNG](media/Lab11_Alternator_Synchronization.png) |
| 12 · Alternator Power | [GIF](media/Lab12_Alternator_Power.gif) | [PNG](media/Lab12_Alternator_Power.png) |

## How a lab is built

- **`.mlapp` (MATLAB App Designer):** The student-facing app, where students wire component terminals, change settings, run the exercise, and view measurements.
- **`.slx` (Simulink / Simscape Electrical):** The simulation model that represents the electrical circuit and calculates its response. Lab-specific MATLAB functions and data sit alongside the app and model as needed.

## How wiring validation works

The validator checks **which terminals share an electrical node**, not where a wire is drawn or the order in which the student connected it. It treats terminals as graph vertices and wires as edges. Each connected group of terminals represents one electrical node. The app can therefore accept different routes or branch layouts that produce the same required terminal groups, while rejecting a missing connection or an unintended short between groups that must stay separate.

For example, connecting A to B and B to C makes the same electrical node as connecting A to B and A to C: all three terminals are electrically common in either drawing. A circuit that leaves C disconnected does not pass that same check. In labs with a dynamically wired Simscape backend, the backend can also check that the simulated terminal groups match the student's circuit.

## Run a lab

Use MATLAB R2025b with Simulink, Simscape, and Simscape Electrical. Keep the folder layout intact. Set MATLAB's current folder to the chosen lab or procedure folder, open its `.mlapp` in App Designer, and select **Run**. Some labs may require additional toolbox features.
