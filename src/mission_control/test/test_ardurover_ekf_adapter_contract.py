"""Static integration safety contract for the read-only EKF adapter."""

from pathlib import Path

import yaml


ROOT = Path(__file__).parents[1]
WS_SRC = ROOT.parent
ADAPTER = WS_SRC / 'ardurover_ekf_adapter'


def test_adapter_uses_existing_router_source_and_generated_decoder():
    source = (ADAPTER / 'src/ardurover_ekf_adapter_node.cpp').read_text()
    decoder = (ADAPTER / 'include' / 'ardurover_ekf_adapter' /
               'mavlink_decode.hpp').read_text()
    assert 'decode_ekf_status_report' in source
    assert 'mavlink_msg_ekf_status_report_decode' in decoder
    assert 'MAVLINK_MSG_ID_EKF_STATUS_REPORT' in source
    assert 'reinterpret_cast<uint8_t *>(wire.payload64)' in decoder
    assert 'create_subscription<mavros_msgs::msg::Mavlink>' in source
    assert 'create_client' not in source
    assert 'create_service' not in source
    assert 'mavlink_sink' not in source


def test_adapter_qos_and_identity_contract():
    source = (ADAPTER / 'src/ardurover_ekf_adapter_node.cpp').read_text()
    assert 'best_effort().durability_volatile()' in source
    for value in ('"/uas1/mavlink_source"', '"target_sysid", 1',
                  '"target_compid", 1', '"estimator_health_timeout_s", 1.5'):
        assert value in source


def test_all_profiles_keep_manual_validation_flags_false():
    for name in ('mission_params.yaml', 'mission_params_dryrun.yaml',
                 'mission_params_race_authorized.yaml'):
        config = yaml.safe_load((ROOT / 'config' / name).read_text())
        ready = config['parkur3_readiness_node']['ros__parameters']
        assert ready['outdoor_velocity_quality_validated'] is False
        assert ready['gps_ekf_outdoor_validated'] is False
        assert ready['estimator_health_contract_validated'] is False
        ekf = config['ardurover_ekf_adapter_node']['ros__parameters']
        assert ekf['mavlink_source_topic'] == '/uas1/mavlink_source'
        assert ekf['estimator_health_timeout_s'] == 1.5
        assert ekf['variance_hard_limit'] == 0.8
