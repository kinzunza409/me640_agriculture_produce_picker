"""
WP0 (section 5): generate printable target PDFs at exact physical scale.

Reads config/targets.yaml and emits one PDF per printed target: the
calibration board, the 3 cube faces, and the EE grid array (a planar
markers_x x markers_y ArUco array, NOT a ChArUco board -- see
docs/eval_handoff.md). No floor tags -- dropped by user decision, chassis
cube + EE grid array only.
Every sheet gets a caliper-verifiable ruler fiducial and a "print at 100%"
warning; every PDF has 2 pages (2 copies) per §5 WP0 ("mounting mistakes
happen and reprinting mid-build costs wall-clock time").

Run first, before any other work package — printing and glue-drying is
wall-clock time that should overlap with the rest of the software build.
"""

import argparse
import pathlib

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from produce_picker_eval.contracts import default_config_path, load_targets  # noqa: E402

MM_PER_INCH = 25.4
LETTER_MM = (215.9, 279.4)  # width, height, portrait
PRINT_PX_PER_MM = 10.0      # ~254 DPI source raster; nearest-neighbor keeps bits sharp
N_COPIES = 2                # §5 WP0: reprinting mid-build costs wall-clock time


def _dictionary(name):
    return cv2.aruco.Dictionary_get(getattr(cv2.aruco, name))


def _rows_runs(mask):
    """Per-row black-pixel run boundaries: list of tuples of (col_start, col_end)."""
    h, w = mask.shape
    padded = np.zeros((h, w + 2), dtype=np.int8)
    padded[:, 1:-1] = mask
    d = np.diff(padded, axis=1)
    runs_per_row = []
    for r in range(h):
        starts = np.flatnonzero(d[r] == 1)
        ends = np.flatnonzero(d[r] == -1)
        runs_per_row.append(tuple(zip(starts.tolist(), ends.tolist())))
    return runs_per_row


def _merge_rows_to_rects(runs_per_row):
    """Merge vertically-identical row run-patterns into (c0, r0, c1, r1) rects."""
    rects = []
    h = len(runs_per_row)
    r = 0
    while r < h:
        pattern = runs_per_row[r]
        r2 = r + 1
        while r2 < h and runs_per_row[r2] == pattern:
            r2 += 1
        for c0, c1 in pattern:
            rects.append((c0, r, c1, r2))
        r = r2
    return rects


def _vectorize_bilevel(ax, img, x0_mm, y0_mm, width_mm, height_mm, zorder=1):
    """
    Draw the black (value==0) regions of a 2D 0/255 array as merged vector rectangles.

    Drawn instead of as an embedded raster image: matplotlib 3.6's PDF
    backend corrupts embedded grayscale raster images
    at these array sizes — confirmed independently with both poppler and
    Ghostscript (Ghostscript reports the emitted PDF violates the Adobe
    spec) — turning markers into diagonal shearing/moire garbage instead of
    the actual pattern. Vector fills have no such failure mode and stay
    pixel-exact at any print or zoom resolution, which also happens to be
    strictly better for a "print at 100%" fiducial than a rasterized one.
    """
    h, w = img.shape
    px_w_mm = width_mm / w
    px_h_mm = height_mm / h
    mask = (img == 0)
    for c0, r0, c1, r1 in _merge_rows_to_rects(_rows_runs(mask)):
        ax.add_patch(plt.Rectangle(
            (x0_mm + c0 * px_w_mm, y0_mm + r0 * px_h_mm),
            (c1 - c0) * px_w_mm, (r1 - r0) * px_h_mm,
            facecolor='black', edgecolor='none', linewidth=0, zorder=zorder))


def _quiet_zone_sheet_mm(marker_mm, dict_name):
    """
    Compute the sheet size needed for a >=1-marker-cell-width quiet zone.

    sheet = marker * (cells + 2) / cells (§5 WP0). cells = bits-per-side + 2
    border cells, e.g. 4x4 dictionaries draw as a 6x6 cell grid (4 data
    bits + 1 border cell each side).
    """
    bits = int(dict_name.split('_')[1].split('X')[0])
    cells = bits + 2
    return marker_mm * (cells + 2) / cells


def _mm_fig(width_mm, height_mm):
    fig = plt.figure(figsize=(width_mm / MM_PER_INCH, height_mm / MM_PER_INCH))
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_xlim(0, width_mm)
    ax.set_ylim(0, height_mm)
    ax.set_aspect('equal')
    ax.invert_yaxis()  # y grows downward, matches page layout intuition
    ax.axis('off')
    return fig, ax


def _draw_ruler(ax, x0_mm, y0_mm, length_mm):
    tick = 2.0
    ax.plot(
        [x0_mm, x0_mm + length_mm], [y0_mm, y0_mm],
        color='black', linewidth=0.75)
    ax.plot(
        [x0_mm, x0_mm], [y0_mm - tick, y0_mm + tick],
        color='black', linewidth=0.75)
    ax.plot(
        [x0_mm + length_mm, x0_mm + length_mm], [y0_mm - tick, y0_mm + tick],
        color='black', linewidth=0.75)
    ax.text(
        x0_mm, y0_mm + tick + 1.5,
        f'{length_mm:.2f} mm nominal — caliper & compare after printing',
        fontsize=6, va='top', ha='left')


def _draw_print_warning(ax, width_mm):
    ax.text(
        width_mm / 2, 4, 'PRINT AT 100% / ACTUAL SIZE — DO NOT "FIT TO PAGE"',
        fontsize=7, ha='center', va='top', weight='bold')


def _draw_marker_sheet(marker_img, marker_mm, sheet_mm, title, page_size_mm=None):
    page_w, page_h = page_size_mm or (sheet_mm, sheet_mm)
    fig, ax = _mm_fig(page_w, page_h)
    ax.add_patch(plt.Rectangle(
        (0, 0), page_w, page_h, facecolor='white', edgecolor='none', zorder=0))
    x0 = (page_w - sheet_mm) / 2
    y0 = (page_h - sheet_mm) / 2
    _vectorize_bilevel(ax, marker_img, x0, y0, sheet_mm, sheet_mm)
    ruler_len = min(100.0, sheet_mm * 0.6)
    _draw_ruler(ax, x0, y0 + sheet_mm + 6, ruler_len)
    ax.text(page_w / 2, y0 - 4, title, fontsize=8, ha='center', va='bottom')
    _draw_print_warning(ax, page_w)
    return fig


def make_marker_pdf(
        out_path, marker_id, marker_mm, sheet_mm, dict_name, title,
        page_size_mm=None, n_copies=N_COPIES):
    dictionary = _dictionary(dict_name)
    px = max(1, int(round(sheet_mm * PRINT_PX_PER_MM)))
    marker_px = max(1, int(round(marker_mm * PRINT_PX_PER_MM)))
    marker_img = cv2.aruco.drawMarker(dictionary, marker_id, marker_px)
    # Composite onto a white sheet-sized canvas so the quiet zone is part of
    # the raster too (belt-and-suspenders on top of the mm-space white page).
    sheet_img = 255 * np.ones((px, px), dtype=np.uint8) if px > 0 else marker_img
    off = (px - marker_px) // 2
    if 0 <= off and off + marker_px <= px:
        sheet_img[off:off + marker_px, off:off + marker_px] = marker_img
    else:
        sheet_img = marker_img

    from matplotlib.backends.backend_pdf import PdfPages
    with PdfPages(out_path) as pdf:
        for copy in range(n_copies):
            fig = _draw_marker_sheet(
                sheet_img, marker_mm, sheet_mm,
                f'{title} (copy {copy + 1}/{n_copies})',
                page_size_mm=page_size_mm)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def _pack_tiles(tiles, max_row_width_mm, margin_mm=10.0):
    """
    Shelf-pack (sheet_w_mm, sheet_h_mm, payload) tiles into rows.

    Starts a new row whenever the next tile would exceed max_row_width_mm.
    All rows land on one page (no pagination) — the page just grows to fit.
    Returns (placements, page_w_mm, page_h_mm) where placements is a list
    of (x0_mm, y0_mm, tile).
    """
    rows, cur_row, cur_w = [], [], margin_mm
    for tile in tiles:
        w = tile[0]
        if cur_row and cur_w + w + margin_mm > max_row_width_mm:
            rows.append(cur_row)
            cur_row, cur_w = [], margin_mm
        cur_row.append(tile)
        cur_w += w + margin_mm
    if cur_row:
        rows.append(cur_row)

    placements = []
    y = margin_mm
    for row in rows:
        row_h = max(tile[1] for tile in row)
        x = margin_mm
        for tile in row:
            placements.append((x, y, tile))
            x += tile[0] + margin_mm
        y += row_h + margin_mm
    page_w = max(
        sum(tile[0] for tile in row) + margin_mm * (len(row) + 1)
        for row in rows)
    page_h = y
    return placements, page_w, page_h


def make_robot_tags_pdf(out_path, cube_cfg, dict_name, n_copies=N_COPIES):
    """
    Combine every tag mounted ON the robot chassis (the 3 cube faces) onto shared sheet(s).

    Packed at least 4-per-sheet instead of one huge page per tag (WP0
    request: reduce prints-per-tag for the robot markers).

    The EE target is a separate physical panel (a grid array, not a single
    tag — see docs/eval_handoff.md item 1) and gets its own dedicated sheet
    via make_ee_array_pdf() instead of sharing this one: at ~30 cm across
    it's far bigger than a cube-face tile and packing it in here would
    dwarf the layout.

    Floor tags stay one-per-file too — they're environment fixtures (placed
    in the world for a gravity-aligned frame), not robot-mounted, so there's
    no reason to share a sheet with the cube prints.
    """
    dictionary = _dictionary(dict_name)

    marker_mm = cube_cfg['marker_length_m'] * 1000.0
    sheet_mm = cube_cfg['sheet_m'] * 1000.0

    tiles = [
        (sheet_mm, sheet_mm, marker_id, marker_mm, f'Cube face "{face}" — id {marker_id}')
        for face, marker_id in cube_cfg['faces'].items()
    ]

    margin_mm = 18.0  # wide enough that one row's ruler caption and the next
    # row's title don't collide in the gap between them
    top_offset_mm = 20.0  # room for the page-level header/print-warning band
    max_row_width_mm = 3 * max(t[0] for t in tiles) + 4 * margin_mm
    placements, page_w, page_h = _pack_tiles(tiles, max_row_width_mm, margin_mm)
    page_h += top_offset_mm

    from matplotlib.backends.backend_pdf import PdfPages
    with PdfPages(out_path) as pdf:
        for copy in range(n_copies):
            fig, ax = _mm_fig(page_w, page_h)
            ax.add_patch(plt.Rectangle(
                (0, 0), page_w, page_h, facecolor='white', edgecolor='none', zorder=0))
            for x0, y0, (sheet_w, sheet_h, marker_id, tile_marker_mm, title) in placements:
                y0 += top_offset_mm
                px = max(1, int(round(sheet_w * PRINT_PX_PER_MM)))
                marker_px = max(1, int(round(tile_marker_mm * PRINT_PX_PER_MM)))
                marker_img = cv2.aruco.drawMarker(dictionary, marker_id, marker_px)
                tile_img = 255 * np.ones((px, px), dtype=np.uint8)
                off = (px - marker_px) // 2
                if 0 <= off and off + marker_px <= px:
                    tile_img[off:off + marker_px, off:off + marker_px] = marker_img
                else:
                    tile_img = marker_img
                _vectorize_bilevel(ax, tile_img, x0, y0, sheet_w, sheet_h)
                ruler_len = min(60.0, sheet_w * 0.6)
                _draw_ruler(ax, x0, y0 + sheet_h + 4, ruler_len)
                ax.text(x0 + sheet_w / 2, y0 - 2, title, fontsize=6, ha='center', va='bottom')
            ax.text(
                page_w / 2, 13,
                f'Robot ArUco tags — chassis cube faces (copy {copy + 1}/{n_copies})',
                fontsize=8, ha='center', va='top', weight='bold')
            _draw_print_warning(ax, page_w)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)
    return page_w, page_h


def make_ee_array_pdf(out_path, ee_cfg, dict_name, n_copies=N_COPIES):
    """
    Render the EE ArUco grid array (docs/ee_aruco_array.jpeg) as one sheet.

    `markers_x` x `markers_y` individual range_dictionary markers, row-major
    (row 0 = top, column 0 = left) starting at `first_marker_id`, spaced
    `marker_separation_m` apart, on one shared white backing — NOT a ChArUco
    board (see docs/eval_handoff.md item 1: the physical EE target turned
    out to be this grid array, not the single tag or the ChArUco board
    originally assumed). Given its own dedicated PDF/function rather than
    reusing make_robot_tags_pdf()'s per-tile packing — at ~4x cube-face-tile
    size it doesn't fit that layout, and unlike the individually-cut cube
    face sheets this whole panel prints and mounts as one piece.

    The outer quiet-zone margin uses the same >=1-cell-width rule as a lone
    marker (§5 WP0, `_quiet_zone_sheet_mm`). The inter-marker
    `marker_separation_m` gap is a separate, independently-set value (7 mm
    in the physical array vs. a nominal ~11.7 mm one-cell-width for a 70 mm
    4x4 marker) — thinner than the outer-margin rule and not something this
    function enforces; see docs/eval_handoff.md for the detection-margin
    caveat that follows from that.
    """
    dictionary = _dictionary(dict_name)
    markers_x = ee_cfg['markers_x']
    markers_y = ee_cfg['markers_y']
    marker_mm = ee_cfg['marker_length_m'] * 1000.0
    sep_mm = ee_cfg['marker_separation_m'] * 1000.0
    first_id = ee_cfg['first_marker_id']

    array_w_mm = markers_x * marker_mm + (markers_x - 1) * sep_mm
    array_h_mm = markers_y * marker_mm + (markers_y - 1) * sep_mm
    outer_margin_mm = (_quiet_zone_sheet_mm(marker_mm, dict_name) - marker_mm) / 2.0
    sheet_w_mm = array_w_mm + 2 * outer_margin_mm
    sheet_h_mm = array_h_mm + 2 * outer_margin_mm

    marker_px = max(1, int(round(marker_mm * PRINT_PX_PER_MM)))
    sheet_px_w = max(1, int(round(sheet_w_mm * PRINT_PX_PER_MM)))
    sheet_px_h = max(1, int(round(sheet_h_mm * PRINT_PX_PER_MM)))
    sheet_img = 255 * np.ones((sheet_px_h, sheet_px_w), dtype=np.uint8)

    pitch_mm = marker_mm + sep_mm
    for row in range(markers_y):
        y0_mm = outer_margin_mm + row * pitch_mm
        y0_px = int(round(y0_mm * PRINT_PX_PER_MM))
        for col in range(markers_x):
            x0_mm = outer_margin_mm + col * pitch_mm
            x0_px = int(round(x0_mm * PRINT_PX_PER_MM))
            marker_id = first_id + row * markers_x + col
            marker_img = cv2.aruco.drawMarker(dictionary, marker_id, marker_px)
            sheet_img[y0_px:y0_px + marker_px, x0_px:x0_px + marker_px] = marker_img

    page_w, page_h = (
        (LETTER_MM[0], LETTER_MM[1]) if sheet_w_mm <= LETTER_MM[0] and sheet_h_mm <= LETTER_MM[1]
        else (sheet_w_mm + 20.0, sheet_h_mm + 30.0))
    x0 = (page_w - sheet_w_mm) / 2
    y0 = (page_h - sheet_h_mm) / 2 + 5

    last_id = first_id + markers_x * markers_y - 1
    from matplotlib.backends.backend_pdf import PdfPages
    with PdfPages(out_path) as pdf:
        for copy in range(n_copies):
            fig, ax = _mm_fig(page_w, page_h)
            ax.add_patch(plt.Rectangle(
                (0, 0), page_w, page_h, facecolor='white', edgecolor='none', zorder=0))
            _vectorize_bilevel(ax, sheet_img, x0, y0, sheet_w_mm, sheet_h_mm)
            ruler_len = min(100.0, sheet_w_mm * 0.6)
            _draw_ruler(ax, x0, y0 - 8, ruler_len)
            ax.text(
                page_w / 2, y0 + sheet_h_mm + 6,
                f'EE ArUco grid array {markers_x}x{markers_y}, marker={marker_mm:.1f}mm nominal, '
                f'sep={sep_mm:.1f}mm nominal, ids {first_id}-{last_id} '
                f'(copy {copy + 1}/{n_copies})',
                fontsize=7, ha='center', va='top')
            _draw_print_warning(ax, page_w)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)
    return page_w, page_h


def make_calibration_board_pdf(out_path, board_cfg, board_dict_name, n_copies=N_COPIES):
    squares_x = board_cfg['squares_x']
    squares_y = board_cfg['squares_y']
    square_mm = board_cfg['square_length_m'] * 1000.0
    marker_mm = board_cfg['marker_length_m'] * 1000.0
    board_w_mm = squares_x * square_mm
    board_h_mm = squares_y * square_mm

    dictionary = _dictionary(board_dict_name)
    board = cv2.aruco.CharucoBoard_create(
        squares_x, squares_y,
        square_mm / 1000.0, marker_mm / 1000.0, dictionary)
    px_w = max(1, int(round(board_w_mm * PRINT_PX_PER_MM)))
    px_h = max(1, int(round(board_h_mm * PRINT_PX_PER_MM)))
    board_img = board.draw((px_w, px_h))

    page_w, page_h = LETTER_MM
    x0 = (page_w - board_w_mm) / 2
    y0 = (page_h - board_h_mm) / 2 + 5  # nudge down to leave room for header

    from matplotlib.backends.backend_pdf import PdfPages
    with PdfPages(out_path) as pdf:
        for copy in range(n_copies):
            fig, ax = _mm_fig(page_w, page_h)
            ax.add_patch(plt.Rectangle(
                (0, 0), page_w, page_h, facecolor='white', edgecolor='none', zorder=0))
            _vectorize_bilevel(ax, board_img, x0, y0, board_w_mm, board_h_mm)
            ruler_len = min(100.0, board_w_mm * 0.6)
            _draw_ruler(ax, x0, y0 - 8, ruler_len)
            ax.text(
                page_w / 2, y0 + board_h_mm + 6,
                f'Calibration ChArUco board {squares_x}x{squares_y}, '
                f'square={square_mm:.2f}mm nominal (copy {copy + 1}/{n_copies})',
                fontsize=8, ha='center', va='top')
            _draw_print_warning(ax, page_w)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--targets', type=pathlib.Path, default=None,
        help='path to targets.yaml (default: package config)')
    parser.add_argument(
        '--out', type=pathlib.Path, default=None,
        help='output directory for PDFs (default: <pkg>/targets_output)')
    args = parser.parse_args(argv)

    targets_path = args.targets or default_config_path('targets.yaml')
    out_dir = args.out or (targets_path.parent.parent / 'targets_output')
    out_dir.mkdir(parents=True, exist_ok=True)

    cfg = load_targets(targets_path)
    range_dict = cfg['range_dictionary']
    board_dict = cfg['board_dictionary']

    print(f'Reading {targets_path}')
    print(f'Writing PDFs to {out_dir}')

    # Calibration board.
    make_calibration_board_pdf(
        out_dir / 'calibration_board.pdf', cfg['calibration_board'], board_dict)
    print('  calibration_board.pdf')

    # Robot-mounted chassis tags (3 cube faces): shared sheet(s), packed at
    # least 4-per-sheet instead of one huge page per tag.
    out_path = out_dir / 'robot_tags.pdf'
    page_w, page_h = make_robot_tags_pdf(out_path, cfg['cube'], range_dict)
    print(f'  {out_path.name}  ({page_w:.0f}mm x {page_h:.0f}mm sheet)')

    # EE grid array: its own dedicated sheet (see make_ee_array_pdf's docstring).
    out_path = out_dir / 'ee_array.pdf'
    page_w, page_h = make_ee_array_pdf(out_path, cfg['ee_tag'], range_dict)
    print(f'  {out_path.name}  ({page_w:.0f}mm x {page_h:.0f}mm sheet)')

    print(
        'Done. Print everything at 100%/actual size, hand to the user for '
        'mounting immediately — printing/glue-drying overlaps with the rest '
        'of the build.')


if __name__ == '__main__':
    main()
