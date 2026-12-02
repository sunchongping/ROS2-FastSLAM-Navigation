import sys
from pathlib import Path

import cv2
import numpy as np
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve()
WORKSPACE_ROOT = HERE.parents[3]
WORKSPACE_SRC = WORKSPACE_ROOT / "src"
if WORKSPACE_SRC.exists():
    sys.path.append(str(WORKSPACE_SRC))
    sys.path.append(str(WORKSPACE_SRC / "slam_utils"))
    sys.path.append(str(WORKSPACE_SRC / "mapping_pkg"))

from slam_utils.map_io import load_pickle_map


OCCUPANCY_THRESH = 70
DISPLAY_SCALE = 4.0
UNKNOWN = -1.0


def load_map() -> tuple[np.ndarray, float]:
    map_path = WORKSPACE_ROOT / "install" / "mapping_pkg" / "share" / "mapping_pkg" / "maps" / "high_res.pkl"
    if not map_path.exists():
        raise FileNotFoundError(f"Map file not found: {map_path}")

    msg = load_pickle_map(map_path, frame_id="map")
    grid = np.array(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
    return grid, float(msg.info.resolution)


def build_occupied_mask(grid: np.ndarray, thresh: int) -> np.ndarray:
    known = grid >= 0
    free = (grid > thresh) & known
    return free.astype(np.uint8) * 255

def get_list_of_points(mask):
    return np.argwhere(mask > 0)

def build_groups(points, group, c_idx, dim):
    if len(points) == 0:
        return

    coords = np.asarray(points, dtype=np.int64)
    data = coords[:, dim].astype(np.float64)
    n = data.shape[0]
    max_components = min(10, n)
    best_bic = None
    best_resp = None
    best_means = None
    base_var = np.var(data) if n > 1 else 1.0

    for k in range(1, max_components + 1):
        quantiles = np.linspace(0, 1, k + 2)[1:-1]
        means = np.quantile(data, quantiles) if k > 1 else np.array([np.mean(data)])
        variances = np.full(k, max(base_var, 1e-3))
        weights = np.full(k, 1.0 / k)

        for _ in range(50):
            diff = data[:, None] - means[None, :]
            inv_var = 1.0 / variances
            pdf = np.exp(-0.5 * diff * diff * inv_var) * np.sqrt(inv_var / (2.0 * np.pi))
            weighted = pdf * weights
            norm = np.clip(np.sum(weighted, axis=1, keepdims=True), 1e-12, None)
            resp = weighted / norm

            Nk = resp.sum(axis=0)
            new_weights = Nk / n
            new_means = (resp * data[:, None]).sum(axis=0) / np.clip(Nk, 1e-12, None)
            new_vars = (resp * (data[:, None] - new_means) ** 2).sum(axis=0) / np.clip(Nk, 1e-12, None)
            new_vars = np.clip(new_vars, 1e-3, None)

            if (
                np.max(np.abs(new_means - means)) < 1e-3
                and np.max(np.abs(new_vars - variances)) < 1e-3
            ):
                weights, means, variances = new_weights, new_means, new_vars
                break

            weights, means, variances = new_weights, new_means, new_vars

        log_likelihood = np.log(np.clip(np.sum(weighted, axis=1), 1e-12, None)).sum()
        bic = -2.0 * log_likelihood + (3 * k - 1) * np.log(n)
        if best_bic is None or bic < best_bic:
            best_bic = bic
            best_resp = resp
            best_means = means

    order = np.argsort(best_means)
    labels = best_resp[:, order].argmax(axis=1)
    group[coords[:, 0], coords[:, 1], dim] = labels
    group[coords[:, 0], coords[:, 1], 2] = c_idx

def get_components(mask):
    num_labels, labels = cv2.connectedComponents(mask, connectivity=8)
    if num_labels <= 1:
        return []

    flat_labels = labels.ravel()
    non_zero_idx = np.nonzero(flat_labels)[0]
    if non_zero_idx.size == 0:
        return []

    coords = np.column_stack(np.unravel_index(non_zero_idx, labels.shape))
    label_vals = flat_labels[non_zero_idx]
    order = np.argsort(label_vals)
    label_vals = label_vals[order]
    coords = coords[order]

    split_idx = np.nonzero(np.diff(label_vals))[0] + 1
    MIN_COMPONENT_SIZE = 10
    return [component for component in np.split(coords, split_idx) if component.size > MIN_COMPONENT_SIZE]

def main():
    grid, _ = load_map()
    mask = build_occupied_mask(grid, OCCUPANCY_THRESH)
    n, m = mask.shape
    group = np.ones(shape=[n, m, 3]) * UNKNOWN
    for c_idx, component in enumerate(get_components(mask)):
        build_groups(component, group, c_idx, 0)
        build_groups(component, group, c_idx, 1)

    group_int = group.astype(np.int64)
    valid = group_int[..., 2] != int(UNKNOWN)
    orientation_map: dict[tuple[int, int, int], str] = {}
    if np.any(valid):
        rows, cols = np.nonzero(valid)
        g0 = group_int[valid, 0]
        g1 = group_int[valid, 1]
        g2 = group_int[valid, 2]

        dims = (int(g0.max()) + 1, int(g1.max()) + 1, int(g2.max()) + 1)
        codes = np.ravel_multi_index((g0, g1, g2), dims)
        order = np.argsort(codes)
        codes = codes[order]
        rows = rows[order]
        cols = cols[order]

        unique_codes, start_idx = np.unique(codes, return_index=True)
        min_rows = np.minimum.reduceat(rows, start_idx)
        max_rows = np.maximum.reduceat(rows, start_idx)
        min_cols = np.minimum.reduceat(cols, start_idx)
        max_cols = np.maximum.reduceat(cols, start_idx)

        span_rows = max_rows - min_rows
        span_cols = max_cols - min_cols
        orientations = np.where(span_rows >= span_cols, "vertical", "horizontal")
        group_keys = np.column_stack(np.unravel_index(unique_codes, dims))
        orientation_map = {tuple(key): orient for key, orient in zip(group_keys, orientations)}

        orientation_ids = (orientations == "horizontal").astype(np.int8)
        code_ids_grid = np.full((n, m), -1, dtype=np.int64)
        code_ids_grid[rows, cols] = np.searchsorted(unique_codes, codes)

        parent = np.arange(unique_codes.size, dtype=np.int64)

        def find(idx: int) -> int:
            while parent[idx] != idx:
                parent[idx] = parent[parent[idx]]
                idx = parent[idx]
            return idx

        def union(a: int, b: int) -> None:
            ra = find(a)
            rb = find(b)
            if ra != rb:
                parent[rb] = ra

        right_cur = code_ids_grid[:, :-1]
        right_nbr = code_ids_grid[:, 1:]
        right_mask = (right_cur >= 0) & (right_nbr >= 0)
        if np.any(right_mask):
            cur_flat = right_cur[right_mask]
            nbr_flat = right_nbr[right_mask]
            same_orient = orientation_ids[cur_flat] == orientation_ids[nbr_flat]
            if np.any(same_orient):
                for a, b in zip(cur_flat[same_orient], nbr_flat[same_orient]):
                    union(int(a), int(b))

        down_cur = code_ids_grid[:-1, :]
        down_nbr = code_ids_grid[1:, :]
        down_mask = (down_cur >= 0) & (down_nbr >= 0)
        if np.any(down_mask):
            cur_flat = down_cur[down_mask]
            nbr_flat = down_nbr[down_mask]
            same_orient = orientation_ids[cur_flat] == orientation_ids[nbr_flat]
            if np.any(same_orient):
                for a, b in zip(cur_flat[same_orient], nbr_flat[same_orient]):
                    union(int(a), int(b))

        roots = np.array([find(int(i)) for i in range(unique_codes.size)], dtype=np.int64)
        rep_idx_for_root: dict[int, int] = {}
        for idx, root in enumerate(roots):
            if root not in rep_idx_for_root or unique_codes[idx] < unique_codes[rep_idx_for_root[root]]:
                rep_idx_for_root[root] = idx

        rep_idx_for_idx = np.array([rep_idx_for_root[root] for root in roots], dtype=np.int64)
        rep_idx_flat = rep_idx_for_idx[code_ids_grid[rows, cols]]
        merged_groups = group_keys[rep_idx_flat]
        group[rows, cols] = merged_groups

        unique_rep_idx = np.unique(rep_idx_for_idx)
        orientation_map = {
            tuple(group_keys[idx]): ("horizontal" if orientation_ids[idx] else "vertical")
            for idx in unique_rep_idx
        }

        group_int = group.astype(np.int64)

    square_groups: set[tuple[int, int, int]] = set()
    valid = group_int[..., 2] != int(UNKNOWN)
    if np.any(valid):
        rows, cols = np.nonzero(valid)
        g0 = group_int[valid, 0]
        g1 = group_int[valid, 1]
        g2 = group_int[valid, 2]

        dims = (int(g0.max()) + 1, int(g1.max()) + 1, int(g2.max()) + 1)
        codes = np.ravel_multi_index((g0, g1, g2), dims)
        order = np.argsort(codes)
        codes = codes[order]
        rows = rows[order]
        cols = cols[order]

        unique_codes, start_idx = np.unique(codes, return_index=True)
        min_rows = np.minimum.reduceat(rows, start_idx)
        max_rows = np.maximum.reduceat(rows, start_idx)
        min_cols = np.minimum.reduceat(cols, start_idx)
        max_cols = np.maximum.reduceat(cols, start_idx)

        side_rows = (max_rows - min_rows) + 1
        side_cols = (max_cols - min_cols) + 1
        min_side = np.maximum(np.minimum(side_rows, side_cols), 1)
        length_ratio = np.maximum(side_rows, side_cols) / min_side

        square_codes = unique_codes[length_ratio < 1.1]
        if square_codes.size:
            square_keys = np.column_stack(np.unravel_index(square_codes, dims))
            square_groups = {tuple(key) for key in square_keys}

    color_dict = {}
    color_dict[-1, -1, -1] = (0, 0, 0)
    color_map = np.ones(shape=[n, m, 3])
    for i in range(n):
        for j in range(m):
            g = tuple(group_int[i, j])
            if g in square_groups:
                c = (1.0, 1.0, 1.0)
            else:
                c = color_dict.get(g, np.ones(3) * UNKNOWN)
                if c[0] == UNKNOWN:
                    c = np.random.uniform(0, 1, 3)
                    color_dict[g] = c
            color_map[i, j] = c

    scaled_color_map = cv2.resize(
        color_map,
        (int(m * DISPLAY_SCALE), int(n * DISPLAY_SCALE)),
        interpolation=cv2.INTER_NEAREST,
    )
    plt.imshow(scaled_color_map)
    plt.axis("off")
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()
