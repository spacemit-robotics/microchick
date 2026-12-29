"""Select an installed Chinese font for Matplotlib diagrams."""
import os

from matplotlib import font_manager, rcParams


def setup_font():
    path = os.environ.get("MICROCHICK_CJK_FONT")
    if path:
        font_manager.fontManager.addfont(path)
        family = font_manager.FontProperties(fname=path).get_name()
    else:
        installed = {font.name for font in font_manager.fontManager.ttflist}
        choices = ("Noto Sans CJK SC", "Source Han Sans SC", "Hiragino Sans GB",
                   "PingFang SC", "Microsoft YaHei", "WenQuanYi Zen Hei", "Noto Sans CJK JP")
        family = next((name for name in choices if name in installed), None)
        if not family:
            raise RuntimeError("Install a Chinese font or set MICROCHICK_CJK_FONT to its file path")
    rcParams["font.family"] = [family, "DejaVu Sans"]
