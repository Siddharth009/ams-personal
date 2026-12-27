"""Write a lightweight SVG preview for accumulated LiDAR maps."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from ams_personal.constants import LIDAR


class SvgMapPlotter:
    """Create side-by-side perspective and top-down SVG map previews."""

    @staticmethod
    def _height_colors() -> np.ndarray:
        return np.asarray(LIDAR.height_color_stops, dtype=float)

    @classmethod
    def _height_color(cls, height: float, lower: float, upper: float) -> str:
        amount = np.clip((height - lower) / (upper - lower or 1.0), 0.0, 1.0)
        colors = cls._height_colors()
        position = amount * (len(colors) - 1)
        index = min(int(position), len(colors) - 2)
        fraction = position - index
        rgb = np.rint(
            colors[index] * (1 - fraction) + colors[index + 1] * fraction
        ).astype(int)
        return "#{:02x}{:02x}{:02x}".format(*rgb)

    @classmethod
    def _add_panel(
        cls,
        svg: list[str],
        points: np.ndarray,
        panel: tuple[int, int, int, int],
        title: str,
        z_limits: tuple[float, float],
    ) -> None:
        x, y, width, height = panel
        svg.extend(
            [
                f'<text x="{x + width / 2}" y="{y - 18}" '
                f'text-anchor="middle" font-size="19">{title}</text>',
                f'<rect x="{x}" y="{y}" width="{width}" height="{height}" '
                'fill="#141f28" stroke="#52616c"/>',
            ]
        )

        for index in range(1, LIDAR.svg_grid_divisions):
            grid_x = x + width * index / LIDAR.svg_grid_divisions
            grid_y = y + height * index / LIDAR.svg_grid_divisions
            svg.extend(
                [
                    f'<line x1="{grid_x}" y1="{y}" x2="{grid_x}" '
                    f'y2="{y + height}" class="grid"/>',
                    f'<line x1="{x}" y1="{grid_y}" '
                    f'x2="{x + width}" y2="{grid_y}" class="grid"/>',
                ]
            )

        minimum = points[:, :2].min(axis=0)
        maximum = points[:, :2].max(axis=0)
        span = maximum - minimum
        padding = LIDAR.svg_panel_padding
        scale = min(
            (width - 2 * padding) / (span[0] or 1),
            (height - 2 * padding) / (span[1] or 1),
        )
        offset_x = x + (width - span[0] * scale) / 2
        offset_y = y + (height - span[1] * scale) / 2

        for px, py, z in points:
            screen_x = offset_x + (px - minimum[0]) * scale
            screen_y = y + height - (
                offset_y - y + (py - minimum[1]) * scale
            )
            fill = cls._height_color(z, *z_limits)
            svg.append(
                f'<circle cx="{screen_x:.2f}" cy="{screen_y:.2f}" '
                f'r="{LIDAR.svg_point_radius}" fill="{fill}" '
                f'fill-opacity="{LIDAR.svg_point_opacity}"/>'
            )

    @classmethod
    def write(cls, points: np.ndarray, output: Path) -> None:
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        if not len(points):
            raise ValueError("The point cloud contains no points")

        lower, upper = np.percentile(
            points[:, 2],
            LIDAR.height_color_percentiles,
        )
        azimuth = math.radians(LIDAR.svg_azimuth_degrees)
        elevation = math.radians(LIDAR.svg_elevation_degrees)
        x, y, z = points.T
        perspective = np.column_stack(
            (
                -math.sin(azimuth) * x + math.cos(azimuth) * y,
                -math.sin(elevation) * math.cos(azimuth) * x
                - math.sin(elevation) * math.sin(azimuth) * y
                + math.cos(elevation) * z,
                z,
            )
        )

        panels = LIDAR.svg_plot_panels
        canvas_width, canvas_height = LIDAR.svg_canvas_size
        svg = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{canvas_width}" '
            f'height="{canvas_height}" '
            f'viewBox="0 0 {canvas_width} {canvas_height}">',
            '<rect width="100%" height="100%" fill="#101820"/>',
            '<style>text{font-family:Arial,sans-serif;fill:#edf3f7}'
            '.muted{fill:#9db0bd}.grid{stroke:#33434f;stroke-width:1}</style>',
            f'<text x="{canvas_width / 2}" y="{LIDAR.svg_title_y}" '
            f'text-anchor="middle" font-size="25" '
            f'font-weight="bold">{output.stem.replace("_visualization", "")}</text>',
            f'<text x="{canvas_width / 2}" y="{LIDAR.svg_subtitle_y}" '
            f'text-anchor="middle" font-size="15" '
            f'class="muted">{len(points):,} points; color = height Z (m); '
            "sensor frame</text>",
        ]
        cls._add_panel(
            svg,
            perspective,
            panels[0],
            "3D perspective",
            (lower, upper),
        )
        cls._add_panel(svg, points, panels[1], "Top-down (X-Y)", (lower, upper))

        colors = cls._height_colors()
        stops = "".join(
            f'<stop offset="{index / (len(colors) - 1) * 100:.0f}%" '
            f'stop-color="#{int(color[0]):02x}{int(color[1]):02x}'
            f'{int(color[2]):02x}"/>'
            for index, color in enumerate(cls._height_colors())
        )
        svg.extend(
            [
                '<text x="1190" y="785" text-anchor="middle" '
                'font-size="15" class="muted">X (m)</text>',
                '<text x="45" y="435" text-anchor="middle" font-size="15" '
                'class="muted">Y (m)</text>',
                f'<defs><linearGradient id="height">{stops}'
                "</linearGradient></defs>",
                '<rect x="625" y="795" width="350" height="14" rx="7" '
                'fill="url(#height)"/>',
                f'<text x="615" y="808" text-anchor="end" font-size="13" '
                f'class="muted">Z {lower:.1f} m</text>',
                f'<text x="985" y="808" font-size="13" class="muted">'
                f"{upper:.1f} m</text>",
                "</svg>",
            ]
        )
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text("\n".join(svg), encoding="utf-8")
