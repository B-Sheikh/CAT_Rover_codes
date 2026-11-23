"""Actionable status from actual telemetry and scan measurements."""
import time

FAULTS={
    1:'Reserved legacy E-stop fault; this S3 profile has no E-stop GPIO. Check firmware version.',
    2:'Receiver missing/stale or CH6 DISARM. Check iBUS GPIO41, voltage conversion, binding and CH6.',
    4:'Firmware output gate: HARDWARE_CONFIRMED false, AUTO disabled by MANUAL_ONLY/ENCODERS_ENABLED/CALIBRATION_CONFIRMED, or PWM/watchdog setup failed. Inspect uploaded HardwareConfig.h.',
    8:'USB command timeout (AUTO or keyboard). Check USB, Pi process, processing load; select radio STOP before retry.',
    16:'Encoder direction/speed/stall fault. Check wheel A/B signals, counts/signs, driver power and mechanical load; select STOP.'}


def explain(cfg,pkt,scan,now=None,serial_error='',lidar_error=''):
    now=time.monotonic() if now is None else now
    reasons=[]
    if serial_error:reasons.append(serial_error)
    if not pkt:reasons.append('No valid controller telemetry. Check controller_port, USB data cable, firmware and dialout permission.')
    else:
        if now-pkt.received>cfg['telemetry_max_age_s']:reasons.append('Controller telemetry stale; last mode is not current.')
        reasons.extend(text for bit,text in FAULTS.items() if pkt.fault&bit)
        if pkt.mode==3:reasons.append('USB keyboard uses PWM effort; encoder calibration and LiDAR are not required. The physical E-stop cuts motor power independently.')
        elif pkt.rc[2]<1250:reasons.append('CH5 is STOP. After checking safety: centre sticks, CH6 ARM, observe CH5 STOP, then CH5 high for dashboard.')
        elif pkt.rc[2]<=1750:reasons.append('CH5 physical MANUAL overrides dashboard AUTO/hold. Use CH5 high to permit dashboard selection.')
        if abs(pkt.rc[0]-1500)>=50 or abs(pkt.rc[1]-1500)>=50:
            reasons.append('Centre CH1 steering and CH2 throttle for mode transfer (neutral is mid travel).')
    if not cfg['hardware_confirmed']:reasons.append('Pi hardware_confirmed=false blocks AUTO only. Complete commissioning before changing it.')
    if lidar_error:reasons.append(lidar_error+'; LiDAR failure blocks AUTO, not radio MANUAL.')
    if scan is None:reasons.append('No LiDAR scan yet. Check lidar_port, adapter power and motor rotation. Manual does not require LiDAR.')
    else:
        if now-scan.received>cfg['lidar_max_age_s']:reasons.append('LiDAR scan too old; inspect USB backlog and scan rate.')
        if len(scan.points)<cfg['lidar_min_points']:reasons.append(f'Only {len(scan.points)} valid LiDAR points; need {cfg["lidar_min_points"]}.')
        # Missing angular sectors are displayed as unknown; coverage does not gate motion.
    return {'reasons':reasons,'rc_ch1_ch2_ch5_ch6':list(pkt.rc) if pkt else None,
        'encoder_counts_FL_RL_FR_RR':list(pkt.counts) if pkt else None,
        'telemetry_age_s':round(now-pkt.received,3) if pkt else None,
        'scan_points':len(scan.points) if scan else 0,
        'scan_age_s':round(now-scan.received,3) if scan else None,
        'scan_max_gap_deg':scan.max_gap_deg if scan else None}
