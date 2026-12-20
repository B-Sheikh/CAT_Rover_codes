#!/usr/bin/env python3
"""Generate the four upright competition AprilTags as a vector A4 PDF and individual PNGs."""
import argparse
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from competition_arena import DEFAULT_TAG_SIZE_M, MARKER_BORDER_M, MARKER_LABEL_M, MARKER_SIDE_LIMIT_M, TAG_LAYOUT


def save_png(directory, tag_id, marker, black_mm):
    pixels_per_mm = 12
    square = round(black_mm * pixels_per_mm)
    border = round(MARKER_BORDER_M * 1000 * pixels_per_mm)
    strip = round(MARKER_LABEL_M * 1000 * pixels_per_mm)
    width = square + 2 * border
    image = Image.new('L', (width, width + strip), 255)
    image.paste(Image.fromarray(marker).resize((square, square), Image.Resampling.NEAREST),
                (border, border + strip))
    # Keep the printed digit in its own strip above the detector's white surround.
    label = np.full((strip, width), 255, dtype=np.uint8)
    text = str(tag_id)
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 2.
    (text_width, text_height), _ = cv2.getTextSize(text, font, scale, 3)
    cv2.putText(label, text, ((width-text_width)//2, (strip+text_height)//2),
                font, scale, 0, 3, cv2.LINE_AA)
    image.paste(Image.fromarray(label))
    image.save(directory / f'apriltag_36h11_{tag_id}.png', dpi=(pixels_per_mm * 25.4,) * 2)


def generate(path, black_mm, png_dir=None):
    max_mm = min(A4[0] / mm - 10, (MARKER_SIDE_LIMIT_M - MARKER_LABEL_M) * 1000) - 2 * MARKER_BORDER_M * 1000
    if not 0 < black_mm <= round(max_mm, 3):
        raise ValueError(f'Choose a black square of at most {max_mm:.0f} mm to leave the A4 print margins and white border')
    if png_dir is not None:
        png_dir.mkdir(parents=True, exist_ok=True)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    modules = dictionary.markerSize + 2
    pdf = canvas.Canvas(str(path), pagesize=A4)
    pdf.setTitle('CAT Rover - AprilTag 36h11 - IDs 0 to 3')
    square = black_mm * mm
    border = MARKER_BORDER_M * 1000 * mm
    label_strip = MARKER_LABEL_M * 1000 * mm
    for tag_id, wall, x_m, y_m, z_m in TAG_LAYOUT:
        x, y = (A4[0]-square)/2, (A4[1]-square)/2
        pdf.setFont('Helvetica-Bold', 14)
        pdf.drawCentredString(A4[0]/2, A4[1]-20*mm, f'APRILTAG 36h11   ID {tag_id}   TOP UP')
        pdf.setFont('Helvetica', 10)
        pdf.drawCentredString(A4[0]/2, A4[1]-28*mm,
            f'{wall.title()} start wall   nominal X {x_m:.2f} m  Y {y_m:.2f} m  Z {z_m:.2f} m')
        pdf.setStrokeGray(.55)
        pdf.rect(x-border, y-border, square+2*border, square+2*border+label_strip)
        pdf.setFillGray(0)
        pdf.setFont('Helvetica-Bold', 14)
        pdf.drawCentredString(A4[0]/2, y+square+border+3*mm, str(tag_id))
        pdf.setFont('Helvetica', 10)
        marker = cv2.aruco.generateImageMarker(dictionary, tag_id, modules)
        if png_dir is not None:
            save_png(png_dir, tag_id, marker, black_mm)
        cell = square / modules
        for row, pixels in enumerate(marker):
            for column, value in enumerate(pixels):
                if value == 0:
                    pdf.rect(x+column*cell, y+(modules-1-row)*cell, cell, cell, fill=1, stroke=0)
        pdf.drawCentredString(A4[0]/2, 22*mm, f'Print at actual size (100%). Measure black square: {black_mm:g} mm.')
        pdf.setStrokeGray(0)
        sx, sy = A4[0]/2 - 25*mm, 14*mm
        pdf.line(sx, sy, sx+50*mm, sy)
        for tx in (sx, sx+50*mm):
            pdf.line(tx, sy-2*mm, tx, sy+2*mm)
        pdf.drawCentredString(A4[0]/2, 7*mm, '50 mm scale check')
        pdf.showPage()
    pdf.save()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('CAC_AprilTags_36h11.pdf'))
    parser.add_argument('--black-mm', type=float, default=DEFAULT_TAG_SIZE_M * 1000)
    parser.add_argument('--png-dir', type=Path, help='Save one numbered PNG per tag in this folder')
    args = parser.parse_args()
    try:
        generate(args.output, args.black_mm, args.png_dir)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
