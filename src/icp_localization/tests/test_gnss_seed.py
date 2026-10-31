from types import SimpleNamespace as NS
import pytest
from icp_localization.gnss_seed import seed_rejection


def inputs():
    return (NS(status=NS(status=2),latitude=35.65,longitude=139.50,
               position_covariance_type=2,position_covariance=[.16,0,0,0,.16,0,0,0,.64]),
            NS(rtk_state=4,num_satellites=42,hdop=.4,correction_age_s=.4,heading_deg=202.,heading_stddev_deg=1.2))


def test_fix_hdop_seed_does_not_treat_hdop_proxy_as_measured_error():
    f,s=inputs()
    assert seed_rejection(f,s,'fix_hdop') is None
    assert seed_rejection(f,s,'receiver_covariance')=='initial_gnss_covariance_exceeds_limit'
    f.position_covariance=[.01,0,0,0,.01,0,0,0,.01]
    assert seed_rejection(f,s,'receiver_covariance') is None


@pytest.mark.parametrize('key,value',[('rtk_state',3),('num_satellites',19),('hdop',1.1),('hdop',float('nan')),('correction_age_s',2.),('correction_age_s',-1.),('heading_stddev_deg',4.),('heading_stddev_deg',0.)])
def test_bad_quality_still_cannot_seed(key,value):
    f,s=inputs();setattr(s,key,value)
    assert seed_rejection(f,s,'fix_hdop') is not None


def test_invalid_coordinates_and_missing_covariance():
    f,s=inputs();f.latitude=float('nan')
    assert seed_rejection(f,s,'fix_hdop')=='initial_gnss_invalid_coordinates'
    f,s=inputs();f.position_covariance_type=0
    assert seed_rejection(f,s)=='initial_gnss_covariance_unknown'
