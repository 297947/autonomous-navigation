# Third-party notices

## CORALL risk-assessment baseline

The `z_membership` and `corall_risk_score` baseline in `src/shipnav/local_planner/corall_risk.py` is adapted from the risk-assessment implementation in:

https://github.com/Klins101/CORALL

Copyright (c) 2025 Dr Pouria Sarhadi, Prof. Wasif Naeem, Klinsmann Agyei

MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

## Runtime dependencies

The following projects are runtime or optional dependencies, not copied wholesale into this repository. Their original licenses and notices remain applicable when installed:

- ShipMMG — MIT: https://github.com/ShipMMG/shipmmg
- pymaneuvering — MIT: https://github.com/nikpau/pymaneuvering
- COLAV Simulator — MIT: https://github.com/ntnu-itk-autonomous-ship-lab/colav-simulator
- LangGraph — MIT: https://github.com/langchain-ai/langgraph
- NetworkX — BSD-3-Clause: https://github.com/networkx/networkx

Always retain upstream LICENSE files in the cloned `repos/` directories.

## Additional upstream projects used as optional dependencies or isolated baselines

The following projects are not vendored into the core package. Their exact revisions are recorded in `configs/upstreams.json`; their own LICENSE files must be retained in `repos/` when fetched.

- ShipMMG — MIT License, copyright Taiga Mitsuyuki. Optional Python MMG backend.
- pymaneuvering — MIT License, copyright Niklas Paulig. Optional Python MMG backend.
- COLAV Simulator — MIT License, copyright NTNU TTO. Optional simulator interfaces and scenario environment.
- RLMPC — MIT License, copyright NTNU-ITK. Isolated Acados/NMPC baseline.
- MPAPF Ship Collision Avoidance Method — MIT License, copyright ZHI. MATLAB baseline.
- CORALL — MIT License, copyright Dr Pouria Sarhadi, Prof. Wasif Naeem and Klinsmann Agyei. The project includes a unit-normalized adaptation of its Z-membership risk-score logic; the upstream full simulator remains an external benchmark.
- seacharts — upstream dependency of COLAV Simulator; its LICENSE is retained with its separately fetched source.

No source code is copied from `automanous-ship-navigation`, because the reviewed repository revision did not contain a LICENSE file. `MARITIME-LLM-DATASET` is also excluded until its license and provenance are verified.
