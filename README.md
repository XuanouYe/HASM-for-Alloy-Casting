# HASM for Alloy Casting

**Hybrid Additive–Subtractive Manufacturing for Room-Temperature Alloy Casting**

Bachelor's thesis project · Mechanical Engineering · Zhejiang University · 2026  
**Author:** Xuanou Ye

A research prototype and Python-based computer-aided manufacturing (CAM) application that combine polymer mold printing, liquid-metal casting and five-axis milling on a shared machine platform. The goal is to manufacture room-temperature-solidifying gallium–indium–copper alloy parts indirectly, rather than attempting to print the liquid metal directly.

The project combines mechanical and mechatronic integration, computational geometry, process optimization, five-axis kinematics, NC programming and experimental manufacturing. The physical prototype and a semi-cylindrical benchmark part demonstrated basic process-chain feasibility; the software remains a research prototype, not a production-ready machine controller.

## Project at a glance

| Area | Main engineering contribution |
| --- | --- |
| Hardware integration | Retrofitted a commercial XYZAC five-axis machine with a pellet-extrusion printing head and a pneumatic liquid-metal casting module. |
| Computational design | Developed algorithms for automatic mold and gating-system generation, build-orientation optimization and internal overhang correction. |
| CAM and motion planning | Implemented multi-stage five-axis toolpath planning, analytic inverse kinematics, geometric collision checks and NC post-processing. |
| Engineering software | Built a modular Python desktop application for STL processing, process configuration, 3D visualization and G-code generation. |
| Experimental validation | Demonstrated the manufacturing route on a 12 mm-diameter, 10 mm-long semi-cylindrical specimen and investigated process defects and fixture limitations. |

## Manufacturing concept

The disposable polymer mold serves as both the casting cavity and a temporary workholding structure during subtractive processing. This transfers geometrical complexity from direct liquid-metal deposition to mold design and subsequent machining.

```mermaid
flowchart TD
    A[Part CAD / STL model] --> B[Orientation and mold design]
    B --> C[Gating and riser geometry]
    C --> D[Printable sacrificial mold]
    D --> E[Granulate extrusion printing]
    E --> F[Liquid alloy casting and solidification]
    F --> G[Five-axis shell removal and finishing]
    G --> H[Cast part and quality evaluation]
    D -. geometry .-> I[CNC toolpath planning]
    C -. geometry .-> I
    I --> J[Inverse kinematics and G-code]
    J --> G
```

## Engineering work and implementation

### 1. Mechanical design and mechatronic system integration

The physical research platform was based on a commercial **HY6040 five-axis engraving machine**, with XYZ linear axes and an A/C trunnion rotary table. The work involved adapting existing equipment rather than designing the underlying CNC machine from scratch.

- Integrated a G5 Pro screw-driven pellet extrusion head for Fused Granulate Fabrication (FGF), including a custom mounting bracket, material feed and thermal-control interfaces.
- Designed a pneumatic liquid-metal dispensing module with a pressure vessel, valve, cylinder-actuated nozzle and mounting structure; considered packaging, tool clearance and interference between process modules.
- Established a common work-coordinate framework for the milling spindle, printing nozzle and casting nozzle, including inter-tool offsets.
- Integrated Mach3 / Flymotion CNC motion control with stepper drives, spindle VFD/PWM control and a separate Marlin-based temperature-control subsystem (thermocouple feedback and PID regulation).
- Designed the interface and switching sequence for the printing, casting and milling operations.

The original machine specifications were approximately 550 × 400 × 150 mm XYZ travel, a 2.2 kW spindle, and A/C rotary axes. These are reference equipment specifications, not measured performance improvements from this project.

### 2. Automated mold design and optimization

The mold-design pipeline works with triangulated STL geometry and jointly considers additive printability, casting geometry and subtractive accessibility.

| Method | Implementation |
| --- | --- |
| Mold generation | Bounding-box-based mold construction and mesh Boolean difference to create the casting cavity. [`moldGenerator.py`](mold/moldGenerator.py) |
| Build-orientation optimization | A genetic algorithm searches two rotation angles using lexicographic objectives: minimize inaccessible machining surface area and required internal support area, with configurable priority and cached evaluations. [`orientationOptimizer.py`](mold/orientationOptimizer.py) |
| Accessibility analysis | Surface sampling, normals, hemispherical ray casting and geometric reachability tests. [`machiningRegionDetector.py`](mold/machiningRegionDetector.py) |
| Printability analysis | Layer-wise mesh sections and polygon operations detect unsupported regions; a separate inner-cavity offset algorithm computes local geometric corrections constrained by cavity geometry and wall thickness. [`supportRegionDetector.py`](mold/supportRegionDetector.py), [`innerSurfaceOffset.py`](mold/innerSurfaceOffset.py) |
| Gating and riser design | Parametric generation of a sprue, runner, gate and riser using mesh cross-sections, surface normals, ray-based thickness estimates and geometric candidate scoring. [`gatingSystem.py`](mold/gatingSystem.py) |

These objectives and geometric heuristics are process-specific: the optimizer is not a finite-element or casting-flow simulation, and the gating algorithm is not a general-purpose casting solver.

### 3. Five-axis CAM, computational geometry and motion planning

A central challenge is that the casting does not have a dedicated fixture: removing the entire shell too early can release the workpiece. The CNC planner therefore organizes machining into four stages:

1. **Shell removal** with protected part and gating regions.
2. **Riser removal.**
3. **Part finishing** while retaining the gating structure as a temporary constraint.
4. **Gate removal** as the final separation step.

Key implementations:

- **Roughing:** Z-level mesh slicing, 2D polygon Boolean operations, cutter-radius offsets, protected-region subtraction and raster toolpaths.
- **Finishing:** a Drop Cutter-inspired height-map projection method using morphological dilation and raster extraction.
- **Tool-axis selection:** greedy set coverage over sampled surfaces to choose candidate orientations, subject to directional accessibility and angular diversity.
- **Collision-risk estimation:** signed distance fields (SDFs), sampled cutter/shank geometry, swept-pose checks and adaptive subdivision; spherical linear interpolation (SLERP) of tool-axis directions.
- **Path linking:** distance- and orientation-aware connection strategies, local/global retracts and keep-out checks.
- **Post-processing:** analytic XYZAC inverse kinematics based on homogeneous transformations and rotary-pivot offsets; A/C branch selection to reduce angular jumps; conversion of cutter-location (CL) positions and tool axes into NC commands.
- **Geometric error compensation:** optional linear interpolation of machine-axis error tables and coordinate corrections using calibration inputs and a model from prior lab research.

Source: [path generation](cnc/pathGenerator.py), [machining strategies](cnc/toolpathStrategies.py), [collision checking](cnc/sweptCollision.py), [SDF backends](cnc/sdfBackend.py), [path linking](cnc/pathLinker.py), [kinematics](cnc/machineKinematics.py), [error compensation](cnc/errorCompensator.py) and [G-code post-processing](cnc/gcodeProcessor.py).

### 4. Additive CAM and multi-process NC integration

The additive stage integrates the external CuraEngine slicer rather than implementing a slicer from scratch.

- Converts process and machine parameters into CuraEngine settings and invokes slicing through Windows Subsystem for Linux (WSL).
- Processes generated G-code to account for pellet-extruder retraction, extrusion scaling, axis mapping, coordinate-system selection and process-specific start/end sequences.
- Implements configurable process transitions using calibrated tool offsets and a sprue-inlet position, connecting additive and casting approach motion in a shared coordinate system.

See [`fdmExecutor.py`](fdmExecutor.py), [`processTransition.py`](processTransition.py), and [`controlConfig.py`](controlConfig.py).

### 5. Desktop engineering application

The PyQt5 application separates user interaction, workflow orchestration, process algorithms, and configuration/data management.

- STL import and export, synchronized interactive 3D views of part and mold geometry, and toolpath previews using PyVista/VTK.
- Configurable mold, additive, casting, and CNC process parameters; JSON configuration import/export.
- Separate cutter-location data and CNC G-code outputs.
- Worker-thread infrastructure for expensive geometry and toolpath calculations, plus Chinese/English UI localization.
- Workflow-state and manifest data structures for coordinating process stages and tracking intermediate artifacts.

The host application primarily performs **offline process planning and NC generation**. Mach3 and the equipment-specific control electronics execute physical machine motion; the Python application is not a real-time CNC firmware or a safety controller.

## Experimental validation

The thesis investigated the complete manufacturing route on a semi-cylindrical specimen (diameter **12 mm**, axial length **10 mm**), using a printed PLA mold, gallium–indium–copper alloy, and in-situ machining on the adapted HY6040 platform.

| Verification activity | Outcome / observation |
| --- | --- |
| Part-to-mold generation | The benchmark geometry was transformed into a mold with a gating system and printed. |
| On-machine casting and milling | A cast specimen was obtained, with shell removal and surface machining demonstrating basic process-chain feasibility. |
| Workholding | The small casting detached before planned gate removal; the final specimen retained sprue and runner geometry. |
| Quality evaluation | Identified transferred print-layer stair-stepping, machining marks and inaccessible local surfaces, incomplete filling, pores and inclusions. |

The work identified improvement directions including build-orientation and layer-height adjustment, local finishing with smaller tools, improved fixturing, and better gating/vent design. These are proposed improvements, not validated performance gains. The thesis does not establish production-grade dimensional accuracy, repeatability, throughput or generalization to arbitrary part geometries.

## Repository structure

```text
.
├── main.py                   # Desktop application entry point
├── controlConfig.py          # Process parameter schema and configuration
├── controlWorkflow.py        # Process sequencing and workflow state
├── dataModel.py              # Geometry results and manifest data structures
├── geometryAdapters.py       # Mesh I/O
├── fdmExecutor.py            # External slicing and additive post-processing
├── processTransition.py      # Inter-process coordinate transitions
├── mold/                     # Mold, orientation, support and gating algorithms
├── cnc/                      # Five-axis planning, collision checks and NC output
├── gui/                      # PyQt5 controllers, panels and 3D viewers
└── testModels/               # Example STL geometry
```

## Getting started (offline exploration)

This is thesis-era source code. A pinned environment, automated test suite and bundled CuraEngine installation are not yet provided.

The core application depends on Python, NumPy, SciPy, Trimesh, Shapely, scikit-image, PyQt5, PyVista, PyVistaQt and VTK. Mesh Booleans and spatial queries may also require Manifold3D and Rtree. Open3D and pysdf are optional SDF backends.

A suggested starting environment for the desktop and geometry modules:

```bash
git clone https://github.com/XuanouYe/HASM-for-Alloy-Casting.git
cd HASM-for-Alloy-Casting
python -m venv .venv
```

Activate the environment (Windows PowerShell: `.\.venv\Scripts\Activate.ps1`; macOS/Linux: `source .venv/bin/activate`), then install the dependencies and launch:

```bash
python -m pip install numpy scipy trimesh shapely scikit-image PyQt5 pyvista pyvistaqt vtk manifold3d rtree
python main.py
```

The dependency list is inferred from source imports and geometry backends, not a tested lockfile.

**Suggested demonstration:** launch the desktop application, load [`testModels/half.cylinder.stl`](testModels/half.cylinder.stl), inspect the part, add gating, generate and preview the mold, and explore the CNC planning and visualization functionality offline.

FDM slicing additionally requires a working CuraEngine build and the associated printer/extruder definition files. The current `fdmExecutor.py` uses WSL and machine-local absolute paths; configure these for your environment before testing slicing.

**Do not send generated NC code directly to a physical machine.** Machine limits, coordinate offsets, calibration, controller compatibility, fixtures, toolpaths and all collision risks must be independently verified by qualified operators. The provided machine configuration is specific to the original research platform.

## Current status and limitations

- The physical prototype and benchmark experiment are documented in the thesis; hardware CAD files, schematics, experiment photographs and raw measurement data are not included in this repository.
- The Python repository contains the main process-planning algorithms, but some integration paths remain incomplete: for example, the separate inner-cavity offset implementation exists, while `MoldGenerator.adjustStructure()` and `MoldGenerator.optimizeOrientation()` are placeholders in the convenience workflow (the GUI calls the dedicated orientation optimizer directly).
- Automatic casting-valve/cylinder actuation through controller I/O and a fully unattended end-to-end workflow are not established. The code implements transition motion and workflow abstractions, not a complete hardware driver.
- Gating generation is heuristic; complex multi-cavity molds, automatic vent optimization, broader geometry testing and quantitative experimental benchmarking remain future work.
- Collision checks use geometric approximations and do not replace machine-level verification. Dependencies, portability, workflow integration, tests and reproducible demo artifacts require further work.

## Technical stack

**Mechanical & controls:** five-axis CNC, FGF, casting, workholding, Mach3, Flymotion, Marlin, PID temperature control, pneumatic actuation, coordinate transforms and G-code.

**Computational engineering:** mesh geometry, polygon operations, ray casting, genetic algorithms, greedy set cover, numerical transformations, SDFs, collision-risk estimation and inverse kinematics.

**Software:** Python, NumPy, SciPy, Trimesh, Shapely, scikit-image, PyQt5, PyVista/VTK, external CuraEngine integration, JSON/STL, modular software architecture.

## Thesis

Xuanou Ye, *Research on Hybrid Additive-Subtractive Manufacturing Equipment for Alloy Casting* (面向合金浇铸的增减材制造装备研究), Bachelor's thesis, School of Mechanical Engineering, Zhejiang University, June 2026.

The project builds on prior laboratory research in pellet extrusion and five-axis geometric error calibration. The thesis documents hardware and controls (Chapter 2), mold-design algorithms (Chapter 3), kinematics and path generation (Chapter 4), and experimental validation and limitations (Chapters 5–6).
