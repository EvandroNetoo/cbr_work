#!/usr/bin/env python3
"""Exporta uma única prévia GIF das rotinas do OLED, sem ROS, luma ou I2C."""

import argparse
from pathlib import Path
import sys
from types import SimpleNamespace

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from base_hardware.face_animation import ExpressoesFaciais  # noqa: E402
from base_hardware.face_navigation import DestinoNavegacao  # noqa: E402


OUTPUT = Path(__file__).resolve().parents[1] / 'docs'
SCALE = 3
CELL = (128 * SCALE + 16, 64 * SCALE + 36)
try:
    FONT = ImageFont.truetype('DejaVuSansMono.ttf', 13)
except OSError:
    FONT = ImageFont.load_default()


def tile(sheet, face, pose, time, column, row, label, destination=None):
    image = Image.new('1', (128, 64))
    face._desenha(ImageDraw.Draw(image), pose, time)
    if destination is not None:
        navigation = DestinoNavegacao()
        navigation.definir(destination, 0)
        image = navigation.compor(image, time)
    x, y = column * CELL[0], row * CELL[1]
    sheet.paste(image.convert('RGB').resize((128 * SCALE, 64 * SCALE),
                                           Image.Resampling.NEAREST), (x + 8, y + 8))
    draw = ImageDraw.Draw(sheet)
    draw.rectangle((x + 6, y + 6, x + 128 * SCALE + 9, y + 64 * SCALE + 9), outline='#666666')
    draw.text((x + 8, y + 64 * SCALE + 16), label, fill='white', font=FONT)


def export(output=OUTPUT):
    output.mkdir(parents=True, exist_ok=True)
    face = ExpressoesFaciais(SimpleNamespace())
    face.definir_id_coleta(3)
    frames = []
    for frame in range(140):
        time = frame / 10
        sheet = Image.new('RGB', (CELL[0] * 4, CELL[1] * 4))
        for i, name in enumerate(face._POSES):
            face._expressao = name
            tile(sheet, face, face._alvo_animado(time), time, i % 4, i // 4, name,
                 destination='WS_5' if name == 'navigate' else None)
        frames.append(sheet.convert('P', palette=Image.Palette.ADAPTIVE, colors=8))
    frames[0].save(output / 'faces_preview.gif', save_all=True, append_images=frames[1:],
                   duration=100, loop=0)

    print(f'Prévia salva em {output / "faces_preview.gif"}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=OUTPUT,
                        help='Pasta de saída (padrão: docs do pacote). Use /tmp para prévias temporárias.')
    args = parser.parse_args()
    export(args.output_dir)
