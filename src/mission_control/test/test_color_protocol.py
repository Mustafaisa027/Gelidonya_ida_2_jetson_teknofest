from mission_control.color_protocol import parse_statustext_color_key


def test_accepts_explicit_color_protocol():
    assert parse_statustext_color_key('COLOR:RED') == 'red'
    assert parse_statustext_color_key(' renk : RAL 6037 ') == 'ral6037'
    assert parse_statustext_color_key('COLOR:siyah') == 'siyah'


def test_rejects_unrelated_flight_controller_text():
    assert parse_statustext_color_key('green sensor healthy') is None
    assert parse_statustext_color_key('battery 13.2V') is None
    assert parse_statustext_color_key('red') is None


def test_rejects_unknown_or_extended_payload():
    assert parse_statustext_color_key('COLOR:orange') is None
    assert parse_statustext_color_key('COLOR:red confidence=0.9') is None
    assert parse_statustext_color_key('') is None
