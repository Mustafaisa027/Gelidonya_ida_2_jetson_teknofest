"""IHA -> IDA hedef renk metin protokolu (ROS'tan bagimsiz)."""

import re


_COLOR_MESSAGE = re.compile(
    r'\s*(?:color|renk)\s*:\s*'
    r'(red|green|black|kirmizi|yesil|siyah|ral\s*3026|ral\s*6037|ral\s*9005)'
    r'\s*',
    flags=re.IGNORECASE,
)


def parse_statustext_color_key(text):
    """Gecerli STATUSTEXT protokolunden normalize renk anahtarini dondur."""
    if not text:
        return None
    match = _COLOR_MESSAGE.fullmatch(text)
    if match is None:
        return None
    return match.group(1).lower().replace(' ', '')
