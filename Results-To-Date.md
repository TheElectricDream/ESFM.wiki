# Results To Date

The numbers the pipeline reaches on the ROT-NOM recording (the lab target spinning at 6.0°/s about a fixed axis, 60–185 s of the recording, 20 million events), scored against the CAD model with the pipeline's own blind scale and against motion capture. Dates refer to the research log kept outside this wiki.

| | 2026-10-10 production | 2026-10-11 production (after the performance pass) |
| --- | ---: | ---: |
| wall time (desktop, MATLAB) | ~1060 s | 181–197 s |
| landmarks | 693 | 675 |
| cloud → CAD, median (p90) | 13.8 mm (54) | 13.0 mm (46) |
| CAD → cloud, median (p90) | 31.2 mm (77) | 30.7 mm (77) |
| landmarks more than 50 mm off the surface | 11.7 % | 9.5 % |
| rotation RMS vs mocap | 1.69° | 2.70° |
| rate vs mocap | −0.4 % | −0.6 % |

The rotation differs by one closure alias (the vote is flat to within a few votes across +2.0…+2.75 %); the cloud, which is the deliverable, is equal or better. The compiled standalone reproduces the production result to the last digit.

On the other recordings (older investigation, before the offline restructure): CIRC-TR-NOM (orbit plus spin) 4.8° / 16.8 mm; the unseen ROT-DARK, ROT-SG and CIRC-TR-DARK hold with untouched options; CIRC-TR-SG fails at initialisation (glare makes the 48 s init 13.6 % slow); CC-TR-NOM (criss-cross, 1 m range change) is not solved (structure scale 0.35).

Open questions, in order: a face-aware phantom filter; a translation hypothesis beside the rate scale in the closure vote so orbiting recordings close; scale for range-changing recordings; densification along edges.
