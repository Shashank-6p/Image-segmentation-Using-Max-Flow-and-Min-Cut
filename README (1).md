# Image Foreground/Background Segmentation (Graph Cuts)

A C++ implementation of interactive image segmentation using the classic
**max-flow/min-cut** formulation: every pixel is a graph node connected to a
virtual **source** (foreground) and **sink** (background) terminal, plus
edges to its neighbors. Running **Ford–Fulkerson** max-flow between source
and sink yields a min-cut that partitions the image into foreground and
background regions.

## How it works

1. **Terminal edges** — each pixel's edge capacity to the source/sink is
   based on its color distance from the image's mean color: pixels far from
   the mean (likely foreground/subject) get a strong pull toward the source;
   pixels close to the mean (likely flat background) get a strong pull
   toward the sink.
2. **Neighbor edges** — each pixel is connected to its right and bottom
   neighbors (4-connected grid) with a Gaussian-weighted smoothness term:
   neighboring pixels with similar color distance get a strong edge,
   encouraging the cut to avoid slicing through uniform regions.
3. **Min-cut = segmentation boundary** — after max-flow, the pixels still
   reachable from the source in the residual graph form the foreground; the
   rest are background.

## Build

Requires a C++17 compiler. No external dependencies beyond the bundled
single-header [stb_image](https://github.com/nothings/stb) libraries
(already included in `include/`).

```bash
make
```

or directly:

```bash
g++ -O2 -std=c++17 -Iinclude src/main.cpp -o segment
```

## Usage

```bash
./segment <input_image> [output_mask.png] [--sigma N] [--sink-thresh N] [--cutout]
```

| Flag | Default | Meaning |
|---|---|---|
| `--sigma N` | 30 | Smoothness falloff for neighbor edges — lower = stricter edge adherence, higher = smoother regions |
| `--sink-thresh N` | 200 | Color-distance threshold favoring background — raise it if too much is classified as foreground |
| `--cutout` | off | Also write `foreground_cutout.png`, an RGBA image with the background made transparent |

Run with no arguments for an interactive prompt.

### Example

```bash
make run IMG=test.png
# or
./segment test.png mask.png --cutout
```

Output:
```
Loaded test.png (120x90, 3 channel(s) in file, forced to RGB)
Running Ford-Fulkerson max-flow (10800 pixel nodes)...
Max flow (min-cut cost) = 2933458
Solve time: 1.365 s
Saved segmentation mask -> mask.png (28.8% foreground)
Saved foreground cutout -> foreground_cutout.png (RGBA)
```

## Notes & limitations

- Uses the whole image's **mean color** as a single background reference,
  which works well for images with a fairly uniform background and a
  distinct subject, but will struggle with busy/textured backgrounds or
  multi-colored subjects. A stronger version would model foreground/
  background as Gaussian Mixture Models (GMMs) fit from user-scribbled
  seed regions, as in GrabCut.
- Ford–Fulkerson with DFS-based augmenting paths is simple and correct but
  not the fastest max-flow algorithm; for large images, a BFS-based
  Edmonds–Karp or a push-relabel/BK algorithm (the latter is what real-time
  interactive segmentation tools typically use) would scale better.
- Only 4-connectivity (right + down neighbors) is used for simplicity;
  8-connectivity gives smoother cuts at the cost of more edges.

## Files

| File | Purpose |
|---|---|
| `src/main.cpp` | Main program: graph construction, Ford–Fulkerson, mask/cutout output |
| `include/stb_image.h`, `include/stb_image_write.h` | Bundled single-header image I/O ([stb](https://github.com/nothings/stb), public domain) |
| `Makefile` | Build (`make`) and run (`make run IMG=...`) targets |
| `test.png` | Small synthetic test image (shapes on a flat background) |
