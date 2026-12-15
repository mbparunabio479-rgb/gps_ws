import math

from emlid_gps.emlid_nmea_driver import parse_gga_quality_fields


def test_parse_gga_rtk_fix_and_float():
    rtk_fix = '$GNGGA,123519,1100.000,N,07654.000,E,4,16,0.7,300.1,M,-85.0,M,1.0,0000*4A'
    res = parse_gga_quality_fields(rtk_fix)
    assert res is not None
    q, sats, hdop = res
    assert q == 4
    assert sats == 16
    assert hdop == 0.7

    rtk_float = '$GNGGA,123520,1100.000,N,07654.000,E,5,12,1.1,300.1,M,-85.0,M,,*4B'
    res_f = parse_gga_quality_fields(rtk_float)
    assert res_f == (5, 12, 1.1)


def test_parse_gga_cold_start_empty_fields():
    cold = '$GNGGA,,,,,,0,00,99.99,,,,,,*56'
    res = parse_gga_quality_fields(cold)
    assert res == (0, 0, 99.99)

    blank = '$GPGGA,,,,,,,,,,,,,,,*7A'
    res_b = parse_gga_quality_fields(blank)
    assert res_b is not None
    assert res_b[0] == 0
    assert res_b[1] == 0
    assert math.isnan(res_b[2])


def test_non_gga_returns_none():
    assert parse_gga_quality_fields('$GNRMC,123519,A,1100.0,N,07654.0,E,0.0,0.0,041226,,,A*00') is None
