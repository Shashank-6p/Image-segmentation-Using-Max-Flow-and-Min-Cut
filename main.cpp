// ============================================================================
// Foreground/Background Image Segmentation via Graph Cuts (Max-Flow/Min-Cut)
// ----------------------------------------------------------------------------
// Models every pixel as a graph node connected to a virtual SOURCE (foreground)
// and SINK (background) terminal, with edge capacities derived from color
// distance to the image's mean color, plus 4-connected neighbor edges weighted
// by local color similarity (a Gaussian smoothness term). Running Ford-Fulkerson
// max-flow between SOURCE and SINK yields a min-cut that separates the image
// into foreground/background regions.
//
// Usage:
//   ./segment <input_image> [output_mask.png] [--sigma N] [--sink-thresh N] [--cutout]
//
// If no arguments are given, falls back to interactive prompt for input name.
// ============================================================================

#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_WRITE_IMPLEMENTATION

#include "stb_image.h"
#include "stb_image_write.h"

#include <bits/stdc++.h>
#include <cmath>
#include <algorithm>
#include <chrono>

using namespace std;

// -------- Ford-Fulkerson (DFS-based augmenting paths) --------

struct Edge {
    int v, cap, rev;
    Edge(int _v, int _cap, int _rev) : v(_v), cap(_cap), rev(_rev) {}
};

struct MaxFlow {
    int N;
    vector<vector<Edge>> adj;
    vector<bool> visited;

    explicit MaxFlow(int n) : N(n), adj(n), visited(n) {}

    void addEdge(int u, int v, int cap) {
        adj[u].push_back(Edge(v, cap, (int)adj[v].size()));
        adj[v].push_back(Edge(u, 0, (int)adj[u].size() - 1));
    }

    int dfs(int u, int t, int flow) {
        if (u == t) return flow;
        visited[u] = true;
        for (auto &e : adj[u]) {
            if (!visited[e.v] && e.cap > 0) {
                int pushed = dfs(e.v, t, min(flow, e.cap));
                if (pushed > 0) {
                    e.cap -= pushed;
                    adj[e.v][e.rev].cap += pushed;
                    return pushed;
                }
            }
        }
        return 0;
    }

    long long fordFulkerson(int s, int t) {
        long long maxFlowTotal = 0;
        int flow;
        while (true) {
            fill(visited.begin(), visited.end(), false);
            flow = dfs(s, t, INT_MAX);
            if (flow == 0) break;
            maxFlowTotal += flow;
        }
        return maxFlowTotal;
    }

    // Nodes reachable from s in the residual graph after max-flow == the
    // "source side" of the min-cut (foreground).
    vector<bool> reachableFromSource(int s) {
        vector<bool> vis(N, false);
        queue<int> q;
        q.push(s);
        vis[s] = true;
        while (!q.empty()) {
            int u = q.front(); q.pop();
            for (auto &e : adj[u]) {
                if (e.cap > 0 && !vis[e.v]) {
                    vis[e.v] = true;
                    q.push(e.v);
                }
            }
        }
        return vis;
    }
};

// -------- CLI option parsing --------

struct Options {
    string inputPath;
    string outputPath = "output_mask.png";
    double sigma = 30.0;          // smoothness falloff for neighbor edges
    double sinkThresh = 200.0;    // color-distance threshold favoring background
    double edgeScale = 5.0;       // scales source/sink capacities
    double neighborWeight = 50.0; // max weight for neighbor (smoothness) edges
    bool cutout = false;          // also write an RGBA cutout of the foreground
};

void printUsage(const char* prog) {
    cout << "Usage: " << prog << " <input_image> [output_mask.png] "
         << "[--sigma N] [--sink-thresh N] [--cutout]\n"
         << "  --sigma N        smoothness falloff for neighbor edges (default 30)\n"
         << "  --sink-thresh N  color-distance threshold favoring background (default 200)\n"
         << "  --cutout         also save foreground_cutout.png (RGBA, background transparent)\n";
}

bool parseArgs(int argc, char** argv, Options &opt) {
    vector<string> positional;
    for (int i = 1; i < argc; i++) {
        string a = argv[i];
        if (a == "--sigma" && i + 1 < argc) {
            opt.sigma = atof(argv[++i]);
        } else if (a == "--sink-thresh" && i + 1 < argc) {
            opt.sinkThresh = atof(argv[++i]);
        } else if (a == "--cutout") {
            opt.cutout = true;
        } else if (a == "-h" || a == "--help") {
            return false;
        } else {
            positional.push_back(a);
        }
    }
    if (positional.empty()) {
        // Fall back to interactive mode for convenience
        cout << "Enter input image name: ";
        string iname;
        cin >> iname;
        if (iname.empty()) return false;
        opt.inputPath = iname;
    } else {
        opt.inputPath = positional[0];
        if (positional.size() > 1) opt.outputPath = positional[1];
    }
    return true;
}

// -------- MAIN --------

int main(int argc, char** argv) {
    Options opt;
    if (!parseArgs(argc, argv, opt)) {
        printUsage(argv[0]);
        return 1;
    }

    int w, h, channels;
    unsigned char* img = stbi_load(opt.inputPath.c_str(), &w, &h, &channels, 3);
    if (!img) {
        cerr << "Error: cannot load image \"" << opt.inputPath << "\": "
             << stbi_failure_reason() << "\n";
        return 1;
    }

    cout << "Loaded " << opt.inputPath << " (" << w << "x" << h << ", "
         << channels << " channel(s) in file, forced to RGB)\n";

    const int pixels = w * h;
    const int S = pixels;
    const int T = pixels + 1;

    MaxFlow g(pixels + 2);
    auto id = [&](int r, int c) { return r * w + c; };

    // Compute mean image color once (used as the reference "background" color)
    double meanR = 0, meanG = 0, meanB = 0;
    for (int i = 0; i < pixels; i++) {
        meanR += img[i * 3 + 0];
        meanG += img[i * 3 + 1];
        meanB += img[i * 3 + 2];
    }
    meanR /= pixels;
    meanG /= pixels;
    meanB /= pixels;

    // Precompute each pixel's color distance from the mean once, since it's
    // reused for both the terminal edges and the neighbor smoothness edges.
    vector<double> dist(pixels);
    for (int i = 0; i < pixels; i++) {
        double dr = img[i * 3 + 0] - meanR;
        double dg = img[i * 3 + 1] - meanG;
        double db = img[i * 3 + 2] - meanB;
        dist[i] = sqrt(dr * dr + dg * dg + db * db);
    }

    // Build graph: terminal edges (source=foreground pull, sink=background pull)
    // plus 4-connected neighbor edges weighted by local color-distance similarity.
    const int dr4[2] = {1, 0};
    const int dc4[2] = {0, 1};

    for (int r = 0; r < h; r++) {
        for (int c = 0; c < w; c++) {
            int p = id(r, c);

            int capSrc = (int)(dist[p] * opt.edgeScale);
            int capSink = (int)(max(0.0, opt.sinkThresh - dist[p]) * opt.edgeScale);

            g.addEdge(S, p, capSrc);
            g.addEdge(p, T, capSink);

            for (int k = 0; k < 2; k++) {
                int nr = r + dr4[k], nc = c + dc4[k];
                if (nr >= 0 && nr < h && nc >= 0 && nc < w) {
                    int q = id(nr, nc);
                    double diff = dist[p] - dist[q];
                    int w_pq = (int)(opt.neighborWeight *
                                      exp(-(diff * diff) / (2 * opt.sigma * opt.sigma)));
                    g.addEdge(p, q, w_pq);
                    g.addEdge(q, p, w_pq);
                }
            }
        }
    }

    cout << "Running Ford-Fulkerson max-flow (" << pixels << " pixel nodes)...\n";
    auto t0 = chrono::steady_clock::now();
    long long flow = g.fordFulkerson(S, T);
    auto t1 = chrono::steady_clock::now();
    double secs = chrono::duration<double>(t1 - t0).count();

    cout << "Max flow (min-cut cost) = " << flow << "\n";
    cout << "Solve time: " << fixed << setprecision(3) << secs << " s\n";

    vector<bool> reachable = g.reachableFromSource(S);

    vector<unsigned char> mask(pixels);
    long long fgCount = 0;
    for (int i = 0; i < pixels; i++) {
        mask[i] = reachable[i] ? 255 : 0;
        fgCount += reachable[i] ? 1 : 0;
    }

    if (!stbi_write_png(opt.outputPath.c_str(), w, h, 1, mask.data(), w)) {
        cerr << "Error: failed to write mask to " << opt.outputPath << "\n";
        stbi_image_free(img);
        return 1;
    }
    cout << "Saved segmentation mask -> " << opt.outputPath
         << " (" << fixed << setprecision(1)
         << (100.0 * fgCount / pixels) << "% foreground)\n";

    if (opt.cutout) {
        vector<unsigned char> rgba(pixels * 4);
        for (int i = 0; i < pixels; i++) {
            rgba[i * 4 + 0] = img[i * 3 + 0];
            rgba[i * 4 + 1] = img[i * 3 + 1];
            rgba[i * 4 + 2] = img[i * 3 + 2];
            rgba[i * 4 + 3] = reachable[i] ? 255 : 0; // transparent background
        }
        string cutoutPath = "foreground_cutout.png";
        if (stbi_write_png(cutoutPath.c_str(), w, h, 4, rgba.data(), w * 4)) {
            cout << "Saved foreground cutout -> " << cutoutPath << " (RGBA)\n";
        } else {
            cerr << "Warning: failed to write cutout image\n";
        }
    }

    stbi_image_free(img);
    return 0;
}
