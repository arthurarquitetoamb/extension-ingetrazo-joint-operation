# Joint operation

Single-file plugin for **IngeTrazo** that performs solid boolean operations on closed solids inside the loose mesh, with **Chamfer** and **Fillet** finishes—including concave seam collars (*engastes*), spool-shaped outward expansion, and spool-shaped cavity excavation.

> Tested on **IngeTrazo 0.6.6** · License **GPL-3.0-or-later**

<img width="1472" height="699" alt="joint" src="https://github.com/user-attachments/assets/c9b2ea4a-91f5-42ad-8a41-bff512898c94" />


## Features

- **Loose-mesh solid detection:** identifies closed solids via connected face components sharing vertices, without needing groups or components.
- **Boolean operations:**
  - `Union`
  - `Subtract` (`A - B`)
  - `Intersect`
- **Geometric finishes:**
  - `None`
  - `Chamfer`
  - `Fillet` (with configurable segment count)
- **Sign-aware `Finish size` behavior:**
  - **Positive:** exact convex half-space clipping for `Chamfer` and circular `Fillet`, plus concave bead collars along internal intersection seams (`Union` and `Subtract`).
  - **Negative (`-=expand`):**
    - On `Intersect` (cylinder/prism with a box), expands the cap–wall rims into a **spool** (*carretel*) shape, keeping the flat caps expanded radially in their own planes with concave arcs (`Fillet`) or angled bevels (`Chamfer`) in a single closed, manifold solid.
    - On `Subtract` (box minus cylinder/prism), carves a **spool-shaped excavation** around the through-hole rims, widening each opening in the face plane and connecting smoothly to the inner tunnel walls.
    - Sizes larger than the available wall height are automatically clamped at the waist (or against the outer face margin for holes) to prevent self-intersection.
    - Convex solids without cap–wall rim loops (such as a plain box) continue to fall back to the outward convex offset.
- **Live previews:** displays previews of **Solid A** and **Solid B** in the panel before committing.
- **Single undo step:** replaces the original loose solids with the result in one history transaction (`Ctrl+Z`) when `SnapshotImport` is available.

## Installation

1. Copy `joint_operation.py` into an **IngeTrazo** plugins folder.
2. Restart **IngeTrazo**.
3. Open **Extensions > Joint operation...**

## Usage

1. Select faces or edges belonging to two closed solids inside the loose mesh.
2. Click **Detect solids** (or use **Add selected solids** / **Remove selected solids** to manage the list).
3. Choose **Solid A**, **Solid B** (use **Swap A/B** if you need to reverse `A - B`), and the desired operation (`Union`, `Subtract`, or `Intersect`).
4. Optionally select a finish under **Finish** (`None`, `Chamfer`, or `Fillet`) and adjust the parameters below.
5. Click **Execute operation**.

## Panel Parameters

| Parameter | Range / Options | Description |
| --- | --- | --- |
| **Operation** | `Union`, `Subtract`, `Intersect` | Boolean operation between Solid A and Solid B. |
| **Finish** | `None`, `Chamfer`, `Fillet` | Type of finish to apply. |
| **Finish size (-=expand)** | `-1000.000` to `1000.000` | Chamfer size or fillet radius. Negative values enable spool expansion / excavation. |
| **Fillet segs** | `2` to `16` | Number of segments used for `Fillet` arcs. |
| **Min angle (deg)** | `1.0` to `170.0` | Minimum dihedral angle to classify an edge as sharp or a seam. |
| **Apply to** | See below | Controls where the finish is applied. |

### `Apply to` Options

- `Auto (Engastes + Result)` — applies concave seam collars on non-convex results, convex finishes on convex results, or spool excavation on `Subtract` with negative sizes.
- `Engastes (concave seams only)` — builds finish collars only along concave intersection seams.
- `Result (post-boolean)` — applies the finish only to the boolean result.
- `Solid A & B (pre-boolean)` — applies the finish to both A and B before the boolean.
- `Solid A only` — applies the finish only to A before the boolean.
- `Solid B only` — applies the finish only to B before the boolean.

## Compatibility

- Tested on **IngeTrazo 0.6.6**.

## License

Distributed under the **GNU General Public License v3.0 or later** (`GPL-3.0-or-later`). See the GPL-3.0 license text for details.
