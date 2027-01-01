### Physics takes about half the memory (ADR 0147)
**Package.** physics
**What changed.** A body, its contacts and a static mesh's triangles take about half the memory they did: 2,000 boxes in a heap 9.1 MB in place of 17.3, 10,000 close together 40 MB in place of 83. Nothing moves differently, to the bit, and a step costs the same or less: 2,000 boxes at rest take 0.10 ms in place of 0.14.
**What to do.** Nothing.
