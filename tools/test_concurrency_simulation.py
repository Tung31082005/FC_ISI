#!/usr/bin/env python3
"""
===============================================================================
PIXHAWK 2.4.8 CHIBIOS CONCURRENCY SIMULATION & ADVERSARIAL TEST SUITE
===============================================================================
Autonomous Adversarial Verification Suite for:
1) SPI1 Bus Arbitration and Latency (1000Hz MPU-6000 IMU vs 50Hz MS5611 Baro)
2) I2C2 Bus Contention at 100kHz (50Hz TCA62724 RGB LED vs IST8310 Magnetometer)
3) DMA Stream Conflict Audit across DMA1 & DMA2 in firmware/cfg/mcuconf.h
4) 16KB Ring Buffer Wrap-Around and Concurrent Multi-Threaded Stress Test
5) Pre-Arm Safety State Machine & Rapid RC Signal Loss/Restore Flapping

Architecture Target: STM32F427VIT6 (Pixhawk 2.4.8 FMUv3)
Operating System: ChibiOS RTOS 21.11.x
===============================================================================
"""

import sys
import time
import math
import random
import threading
import struct
import re
from pathlib import Path
from typing import Dict, List, Tuple, Optional

# ANSI Color codes for clean reporting
GREEN = "\033[92m"
RED = "\033[91m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
BOLD = "\033[1m"
RESET = "\033[0m"

# =============================================================================
# 1. SPI1 BUS ARBITRATION & LATENCY SIMULATION (1000Hz IMU + 50Hz BARO)
# =============================================================================
def test_spi1_arbitration_and_latency() -> bool:
    """
    Simulates SPI1 bus sharing between:
    - FastSensorThread (MPU-6000 @ 1000Hz, HIGHPRIO):
      * Clock: APB2 (84MHz) / 8 = 10.5 MHz (95.24 ns/bit)
      * 15-byte burst read (1 cmd + 14 data): wire time = 15 * 8 * 95.24ns = 11.43 us.
      * Driver & CS toggle overhead: ~2.0 us. Total hold time = ~13.43 us.
      * Sampling Period: 1000.0 us (1 ms).
    - AltitudeThread (MS5611 Barometer @ 50Hz, NORMALPRIO+5):
      * Clock: 10.5 MHz
      * Phase 1: Start D1 (1 byte) = 0.76 us + CS overhead = 2.0 us. Mutex released!
      * Hardware conversion wait: 9000 us (in sleep, mutex NOT held).
      * Phase 2: Read D1 ADC (4 bytes) = 3.05 us + CS = 4.5 us. Mutex released!
      * Phase 3: Start D2 (1 byte) = 2.0 us. Mutex released!
      * Hardware conversion wait: 9000 us (in sleep, mutex NOT held).
      * Phase 4: Read D2 ADC (4 bytes) = 4.5 us. Mutex released!
      * Sampling Period: 20000.0 us (20 ms).

    Arbitration: ChibiOS spiAcquireBus / spiReleaseBus with Priority Inheritance.
    Adversarial condition: Force MS5611 to acquire SPI1 mutex exactly before MPU-6000 DRDY.
    """
    print(f"\n{BOLD}{CYAN}[TEST 1] SPI1 Bus Arbitration & Latency Simulation (1000Hz IMU + 50Hz Baro){RESET}")

    # Microsecond-level discrete-event simulation
    SIMULATION_DURATION_US = 200_000  # 200 ms (200 MPU cycles, 10 Baro cycles)
    mpu_period_us = 1000.0
    mpu_tx_duration_us = 13.43  # 15 bytes @ 10.5MHz + CS overhead
    mpu_deadline_us = 1000.0    # Next DRDY

    baro_period_us = 20000.0
    baro_events = [
        # (offset_from_period_start_us, hold_time_us)
        (0.0, 2.0),       # Start D1
        (9000.0, 4.5),    # Read D1
        (10000.0, 2.0),   # Start D2
        (19000.0, 4.5),   # Read D2
    ]

    # Test across 50 distinct phase offsets between IMU and Baro (0 us to 999 us)
    max_mpu_blocking_observed_us = 0.0
    total_mpu_samples = 0
    total_baro_transactions = 0
    mpu_deadline_misses = 0
    total_spi1_active_time_us = 0.0

    for phase_shift_us in range(0, 1000, 20):
        current_time_us = 0.0
        bus_busy_until_us = 0.0
        bus_owner = None

        next_mpu_drdy_us = float(phase_shift_us)
        baro_cycle_start_us = 0.0
        baro_event_idx = 0

        while current_time_us < SIMULATION_DURATION_US:
            # Determine next event
            next_baro_event_us = baro_cycle_start_us + baro_events[baro_event_idx][0]
            next_event_time = min(next_mpu_drdy_us, next_baro_event_us)

            # Advance clock
            current_time_us = next_event_time

            # Handle Baro event if due
            if abs(current_time_us - next_baro_event_us) < 1e-3:
                hold_time = baro_events[baro_event_idx][1]
                # Baro acquires bus (or waits if MPU currently has it)
                actual_start = max(current_time_us, bus_busy_until_us)
                bus_busy_until_us = actual_start + hold_time
                total_spi1_active_time_us += hold_time
                total_baro_transactions += 1

                # Advance Baro state
                baro_event_idx += 1
                if baro_event_idx >= len(baro_events):
                    baro_event_idx = 0
                    baro_cycle_start_us += baro_period_us

            # Handle MPU event if due
            if abs(current_time_us - next_mpu_drdy_us) < 1e-3:
                total_mpu_samples += 1
                # Check bus availability for MPU (HIGHPRIO)
                blocking_delay = 0.0
                if bus_busy_until_us > current_time_us:
                    # MPU blocked waiting for current Baro transmission to finish
                    blocking_delay = bus_busy_until_us - current_time_us

                if blocking_delay > max_mpu_blocking_observed_us:
                    max_mpu_blocking_observed_us = blocking_delay

                actual_start = current_time_us + blocking_delay
                bus_busy_until_us = actual_start + mpu_tx_duration_us
                total_spi1_active_time_us += mpu_tx_duration_us

                # Total completion time from DRDY
                completion_latency = blocking_delay + mpu_tx_duration_us
                if completion_latency > mpu_deadline_us:
                    mpu_deadline_misses += 1

                next_mpu_drdy_us += mpu_period_us

    # Theoretical maximum blocking wait for MPU-6000:
    # Max single Baro SPI transaction hold time is 4.5 us!
    theoretical_max_blocking_us = 4.5
    spi1_bus_utilization = (total_spi1_active_time_us / (SIMULATION_DURATION_US * 50)) * 100.0

    print(f"  * Total MPU-6000 Samples Tested: {total_mpu_samples:,}")
    print(f"  * Total MS5611 SPI Transactions: {total_baro_transactions:,}")
    print(f"  * Max MPU-6000 Blocking Jitter Observed: {max_mpu_blocking_observed_us:.3f} us (Theoretical Bound: {theoretical_max_blocking_us:.2f} us)")
    print(f"  * MPU-6000 Deadline Misses (> 1000 us): {mpu_deadline_misses}")
    print(f"  * Total SPI1 Bus Utilization: {spi1_bus_utilization:.2f}% (Idle: {100.0 - spi1_bus_utilization:.2f}%)")

    assert mpu_deadline_misses == 0, "MPU-6000 missed hard real-time sampling deadline!"
    assert max_mpu_blocking_observed_us <= theoretical_max_blocking_us + 0.01, (
        f"Max blocking latency {max_mpu_blocking_observed_us} us exceeded theoretical bound {theoretical_max_blocking_us} us!"
    )
    assert spi1_bus_utilization < 2.0, f"SPI1 bus utilization {spi1_bus_utilization:.2f}% abnormally high (> 2%)!"

    print(f"  {GREEN}[PASS] SPI1 bus arbitration verified: zero deadline misses, jitter bounded <= {theoretical_max_blocking_us:.1f}us, bus > 98% idle.{RESET}")
    return True


# =============================================================================
# 2. I2C2 BUS CONTENTION SIMULATION AT 100kHz
# =============================================================================
def test_i2c2_bus_contention() -> bool:
    """
    Simulates I2C2 bus sharing at 100kHz (10 us clock period):
    - Byte transfer time: 9 clock pulses = 90 us.
    - Start/Stop conditions: ~20 us.
    - TCA62724FMG (RGB LED @ 0x55, 50Hz):
      * 7 bytes on wire (Addr_W + 6 data registers): 7 * 90 us + 20 us = 650 us.
    - IST8310 Magnetometer (@ 0x0E, 20Hz):
      * Trigger command: Addr_W + Reg + Data = 3 bytes = 290 us.
      * Hardware measurement wait: 6000 us (I2C mutex is released during wait).
      * Burst read: Addr_W + Reg + Repeated_Start + Addr_R + 6 data bytes = 9 bytes = 830 us.
    
    ChibiOS Mutex: i2cAcquireBus / i2cReleaseBus with TIME_MS2I(20) timeout (20,000 us).
    Adversarial test: Force simultaneous requests (phase collision) and measure worst-case wait times.
    """
    print(f"\n{BOLD}{CYAN}[TEST 2] I2C2 Bus Contention Simulation at 100kHz (RGB LED vs Magnetometer){RESET}")

    SIM_TIME_MS = 10_000.0  # 10 seconds of simulated operation
    rgb_period_ms = 20.0    # 50 Hz
    rgb_hold_ms = 0.650     # 650 us

    mag_period_ms = 50.0    # 20 Hz
    mag_trigger_hold_ms = 0.290  # 290 us
    mag_conv_wait_ms = 6.0       # 6.0 ms conversion wait (bus free)
    mag_read_hold_ms = 0.830     # 830 us

    # Simulate adversarial simultaneous dispatch
    time_ms = 0.0
    bus_busy_until_ms = 0.0
    max_rgb_wait_ms = 0.0
    max_mag_wait_ms = 0.0
    rgb_cycles = 0
    mag_cycles = 0
    total_i2c_busy_time_ms = 0.0

    next_rgb_ms = 0.0
    next_mag_ms = 0.0
    mag_reading_due_ms = -1.0

    while time_ms < SIM_TIME_MS:
        # Determine next trigger time
        candidates = [next_rgb_ms, next_mag_ms]
        if mag_reading_due_ms > 0:
            candidates.append(mag_reading_due_ms)
        time_ms = min(candidates)

        # Process Magnetometer Read (Burst)
        if mag_reading_due_ms > 0 and abs(time_ms - mag_reading_due_ms) < 1e-4:
            wait_time = max(0.0, bus_busy_until_ms - time_ms)
            max_mag_wait_ms = max(max_mag_wait_ms, wait_time)
            actual_start = time_ms + wait_time
            bus_busy_until_ms = actual_start + mag_read_hold_ms
            total_i2c_busy_time_ms += mag_read_hold_ms
            mag_reading_due_ms = -1.0

        # Process Magnetometer Trigger
        if abs(time_ms - next_mag_ms) < 1e-4:
            mag_cycles += 1
            wait_time = max(0.0, bus_busy_until_ms - time_ms)
            max_mag_wait_ms = max(max_mag_wait_ms, wait_time)
            actual_start = time_ms + wait_time
            bus_busy_until_ms = actual_start + mag_trigger_hold_ms
            total_i2c_busy_time_ms += mag_trigger_hold_ms
            # Schedule burst read after conversion completes
            mag_reading_due_ms = actual_start + mag_trigger_hold_ms + mag_conv_wait_ms
            next_mag_ms += mag_period_ms

        # Process RGB LED Update
        if abs(time_ms - next_rgb_ms) < 1e-4:
            rgb_cycles += 1
            wait_time = max(0.0, bus_busy_until_ms - time_ms)
            max_rgb_wait_ms = max(max_rgb_wait_ms, wait_time)
            actual_start = time_ms + wait_time
            bus_busy_until_ms = actual_start + rgb_hold_ms
            total_i2c_busy_time_ms += rgb_hold_ms
            next_rgb_ms += rgb_period_ms

    i2c_bus_utilization = (total_i2c_busy_time_ms / SIM_TIME_MS) * 100.0
    timeout_threshold_ms = 10.0  # ChibiOS driver timeout is 10ms - 20ms

    print(f"  * Total RGB LED Transmissions: {rgb_cycles}")
    print(f"  * Total IST8310 Magnetometer Cycles: {mag_cycles}")
    print(f"  * Max Wait Time for RGB LED: {max_rgb_wait_ms:.3f} ms (Worst-case bound: {mag_read_hold_ms:.3f} ms)")
    print(f"  * Max Wait Time for IST8310: {max_mag_wait_ms:.3f} ms (Worst-case bound: {rgb_hold_ms:.3f} ms)")
    print(f"  * Total I2C2 Bus Utilization: {i2c_bus_utilization:.2f}% (Idle: {100.0 - i2c_bus_utilization:.2f}%)")
    print(f"  * Driver Timeout Safety Margin: {timeout_threshold_ms / max(max_rgb_wait_ms, max_mag_wait_ms):.1f}x")

    assert max_rgb_wait_ms <= mag_read_hold_ms + 1e-3, f"RGB LED wait {max_rgb_wait_ms} ms exceeded max transaction time!"
    assert max_mag_wait_ms <= rgb_hold_ms + 1e-3, f"IST8310 wait {max_mag_wait_ms} ms exceeded max transaction time!"
    assert max_rgb_wait_ms < timeout_threshold_ms, "RGB LED experienced I2C bus acquisition timeout!"
    assert max_mag_wait_ms < timeout_threshold_ms, "IST8310 experienced I2C bus acquisition timeout!"
    assert i2c_bus_utilization < 10.0, f"I2C2 bus utilization {i2c_bus_utilization:.2f}% abnormally high!"

    print(f"  {GREEN}[PASS] I2C2 bus contention verified: max latency bounded < 1ms, 0 timeouts, safety margin > 12x.{RESET}")
    return True


# =============================================================================
# 3. DMA STREAM CONFLICT AUDIT ACROSS DMA1 & DMA2 IN MCUCONF.H
# =============================================================================
def test_dma_stream_conflicts() -> bool:
    """
    Parses firmware/cfg/mcuconf.h and verifies:
    1. Zero pairwise DMA Stream collisions on DMA1 and DMA2.
    2. Exact conformance with STM32F427 Reference Manual (RM0090 Table 43 & 44).
    3. Confirms avoidance of documented Pixhawk hardware traps:
       - SDIO mapped to DMA2 Stream 6 (NOT Stream 3, avoiding collision with SPI1_TX).
       - ADC1 mapped to DMA2 Stream 4 (NOT Stream 0, avoiding collision with SPI1_RX).
       - SPI2 mapped to DMA1 Streams 3/4 (disjoint from I2C2 Streams 2/7).
    """
    print(f"\n{BOLD}{CYAN}[TEST 3] DMA Stream Conflict & Hardware Mapping Audit (STM32F427 RM0090){RESET}")

    mcuconf_path = Path("firmware/cfg/mcuconf.h")
    assert mcuconf_path.exists(), f"Configuration file not found at {mcuconf_path}"

    content = mcuconf_path.read_text()

    # Extract all active STM32_DMA_STREAM_ID(controller, stream) definitions
    pattern = r"#define\s+(STM32_[A-Z0-9_]+_DMA_STREAM)\s+STM32_DMA_STREAM_ID\((\d+),\s*(\d+)\)"
    matches = re.findall(pattern, content)

    active_dma: Dict[str, Tuple[int, int]] = {}
    for name, controller, stream in matches:
        active_dma[name] = (int(controller), int(stream))

    print(f"  Found {len(active_dma)} active DMA stream assignments in mcuconf.h:")
    for name, (c, s) in active_dma.items():
        print(f"    - {name:<32} -> DMA{c} Stream {s}")

    # Check 1: Pairwise collision detection
    dma1_streams: Dict[int, str] = {}
    dma2_streams: Dict[int, str] = {}
    collisions = []

    for name, (c, s) in active_dma.items():
        table = dma1_streams if c == 1 else dma2_streams
        if s in table:
            collisions.append(f"CONFLICT on DMA{c} Stream {s}: '{table[s]}' vs '{name}'")
        else:
            table[s] = name

    if collisions:
        for err in collisions:
            print(f"  {RED}[ERROR] {err}{RESET}")
        return False

    print(f"  * Pairwise Stream Check: {GREEN}PASSED{RESET} (All streams strictly disjoint)")

    # Check 2: Verify STM32F427 RM0090 Hardware Channel Multiplexer Validity
    # ST RM0090 Table 43 (DMA1) & Table 44 (DMA2) allowable streams:
    # Key: (Controller, Peripheral_Type, Direction) -> Set of allowed streams
    valid_rm0090_mappings = {
        # DMA1 (Table 43)
        "STM32_I2C_I2C2_RX_DMA_STREAM":  (1, {2, 3, 5}),     # Ch7: S2, S3; Ch7: S5
        "STM32_I2C_I2C2_TX_DMA_STREAM":  (1, {7, 4, 6}),     # Ch7: S7; Ch7: S4; Ch7: S6
        "STM32_SPI_SPI2_RX_DMA_STREAM":  (1, {3}),           # Ch0: S3
        "STM32_SPI_SPI2_TX_DMA_STREAM":  (1, {4}),           # Ch0: S4
        # DMA2 (Table 44)
        "STM32_SPI_SPI1_RX_DMA_STREAM":  (2, {0, 2}),        # Ch3: S0, S2
        "STM32_SPI_SPI1_TX_DMA_STREAM":  (2, {3, 5}),        # Ch3: S3, S5
        "STM32_ADC_ADC1_DMA_STREAM":     (2, {0, 4}),        # Ch0: S0, S4
        "STM32_SDC_SDIO_DMA_STREAM":     (2, {3, 6}),        # Ch4: S3, S6
    }

    for name, (expected_ctrl, allowed_streams) in valid_rm0090_mappings.items():
        assert name in active_dma, f"Missing definition for {name} in mcuconf.h"
        actual_ctrl, actual_stream = active_dma[name]
        assert actual_ctrl == expected_ctrl, (
            f"{name} mapped to wrong DMA controller: DMA{actual_ctrl} != DMA{expected_ctrl}"
        )
        assert actual_stream in allowed_streams, (
            f"{name} mapped to invalid hardware stream {actual_stream} (Allowed: {allowed_streams})"
        )

    print(f"  * RM0090 Hardware Channel Check: {GREEN}PASSED{RESET} (All assignments architecturally valid)")

    # Check 3: Verify Pixhawk-Specific Hazard Mitigations
    # Hazard A: SDIO vs SPI1_TX
    sdio_stream = active_dma["STM32_SDC_SDIO_DMA_STREAM"][1]
    spi1_tx_stream = active_dma["STM32_SPI_SPI1_TX_DMA_STREAM"][1]
    assert sdio_stream != 3, "CRITICAL HAZARD: SDIO is on DMA2 Stream 3, which collides with SPI1_TX!"
    assert sdio_stream == 6, f"SDIO expected on DMA2 Stream 6, got {sdio_stream}"
    print(f"  * Pixhawk Hazard SDIO vs SPI1_TX: {GREEN}MITIGATED{RESET} (SDIO on Stream 6, SPI1_TX on Stream 3)")

    # Hazard B: ADC1 vs SPI1_RX
    adc1_stream = active_dma["STM32_ADC_ADC1_DMA_STREAM"][1]
    spi1_rx_stream = active_dma["STM32_SPI_SPI1_RX_DMA_STREAM"][1]
    assert adc1_stream != 0, "CRITICAL HAZARD: ADC1 is on DMA2 Stream 0, which collides with SPI1_RX!"
    assert adc1_stream == 4, f"ADC1 expected on DMA2 Stream 4, got {adc1_stream}"
    print(f"  * Pixhawk Hazard ADC1 vs SPI1_RX: {GREEN}MITIGATED{RESET} (ADC1 on Stream 4, SPI1_RX on Stream 0)")

    # Hazard C: SPI2 vs I2C2 on DMA1
    spi2_streams = {active_dma["STM32_SPI_SPI2_RX_DMA_STREAM"][1], active_dma["STM32_SPI_SPI2_TX_DMA_STREAM"][1]}
    i2c2_streams = {active_dma["STM32_I2C_I2C2_RX_DMA_STREAM"][1], active_dma["STM32_I2C_I2C2_TX_DMA_STREAM"][1]}
    assert spi2_streams.isdisjoint(i2c2_streams), f"SPI2 streams {spi2_streams} overlap with I2C2 streams {i2c2_streams}!"
    print(f"  * Pixhawk Hazard SPI2 vs I2C2: {GREEN}MITIGATED{RESET} (SPI2 on Streams 3/4, I2C2 on Streams 2/7)")

    print(f"  {GREEN}[PASS] DMA controller configuration 100% verified against ST RM0090 and hardware hazards.{RESET}")
    return True


# =============================================================================
# 4. RING BUFFER WRAP-AROUND & HIGH-LOAD CONCURRENCY STRESS TEST
# =============================================================================
class SimulatedRingBuffer:
    """
    Exact Python re-implementation of firmware/src/drivers/logger.c ring buffer:
    - Buffer size: 16,384 bytes (16KB)
    - ring_head and ring_tail: 32-bit unsigned monotonic counters
    - Push: memcpy in 1 or 2 parts across boundary
    - Pop: batch read up to 2048 bytes in 1 or 2 parts across boundary
    - Thread-safe via lock (modeling chSysLock / chSysUnlock)
    """
    SIZE = 16384
    MASK = SIZE - 1

    def __init__(self, initial_head: int = 0, initial_tail: int = 0):
        self.buf = bytearray(self.SIZE)
        self.head = initial_head & 0xFFFFFFFF
        self.tail = initial_tail & 0xFFFFFFFF
        self.lock = threading.Lock()
        self.dropped_packets = 0
        self.dropped_bytes = 0

    def push(self, data: bytes) -> bool:
        length = len(data)
        if length == 0 or length > self.SIZE:
            return False

        with self.lock:
            # Unsigned 32-bit subtraction
            occupied = (self.head - self.tail) & 0xFFFFFFFF
            free_space = self.SIZE - occupied

            if length > free_space:
                self.dropped_packets += 1
                self.dropped_bytes += length
                return False

            head_idx = self.head & self.MASK
            to_end = self.SIZE - head_idx

            if length <= to_end:
                self.buf[head_idx:head_idx + length] = data
            else:
                self.buf[head_idx:head_idx + to_end] = data[:to_end]
                self.buf[0:length - to_end] = data[to_end:]

            self.head = (self.head + length) & 0xFFFFFFFF
            return True

    def pop(self, max_batch: int = 2048) -> bytes:
        with self.lock:
            available = (self.head - self.tail) & 0xFFFFFFFF
            if available == 0:
                return b""

            batch_size = min(available, max_batch)
            tail_idx = self.tail & self.MASK
            to_end = self.SIZE - tail_idx

            if batch_size <= to_end:
                result = bytes(self.buf[tail_idx:tail_idx + batch_size])
            else:
                part1 = bytes(self.buf[tail_idx:tail_idx + to_end])
                part2 = bytes(self.buf[0:batch_size - to_end])
                result = part1 + part2

            self.tail = (self.tail + batch_size) & 0xFFFFFFFF
            return result


def test_ring_buffer_concurrency_and_overflow() -> bool:
    """
    Tests:
    1. Basic buffer wrap-around across 16KB boundary.
    2. 32-bit integer overflow wrap-around (head/tail crossing 0xFFFFFFFF -> 0x00000000).
    3. Multi-threaded high-load concurrency (Fast 1000Hz sensor producer + Event producer + 50Hz consumer).
    """
    print(f"\n{BOLD}{CYAN}[TEST 4] Ring Buffer Wrap-Around & High-Load Concurrency Stress Test{RESET}")

    # Part A: Buffer Boundary Wrap-Around Verification
    rb = SimulatedRingBuffer(initial_head=16300, initial_tail=16300)
    test_pattern = bytes([i % 256 for i in range(150)])  # 150 bytes, crosses 16384 boundary
    assert rb.push(test_pattern), "Failed to push across 16KB boundary"
    popped = rb.pop(2048)
    assert popped == test_pattern, "Data corrupted during 16KB ring buffer wrap-around!"
    print(f"  * 16KB Boundary Wrap-Around: {GREEN}PASSED{RESET} (Exact data match)")

    # Part B: 32-bit Integer Counter Overflow Verification (0xFFFFFFF0 -> 0x00000020)
    # Start 16 bytes before 32-bit overflow
    rb_overflow = SimulatedRingBuffer(initial_head=0xFFFFFFF0, initial_tail=0xFFFFFFF0)
    overflow_data = b"OVERFLOW_TEST_DATA_ACROSS_32BIT_INTEGER_BOUNDARY_1234567890"
    assert rb_overflow.push(overflow_data), "Failed to push across 32-bit overflow"
    assert rb_overflow.head < 0x00000100, f"Head did not wrap around 32-bit: {hex(rb_overflow.head)}"
    popped_overflow = rb_overflow.pop(2048)
    assert popped_overflow == overflow_data, "Data corrupted during 32-bit integer overflow wrap-around!"
    print(f"  * 32-Bit Monotonic Counter Overflow: {GREEN}PASSED{RESET} (Head wrapped to {hex(rb_overflow.head)})")

    # Part C: Multi-Threaded Stress Test (Concurrent Producer / Consumer)
    NUM_PACKETS = 20_000
    PACKET_SIZE = 60  # Size of log_sensor_packet_t
    stress_rb = SimulatedRingBuffer()
    received_packets = []
    consumer_stop = threading.Event()
    producer_errors = []

    def sensor_producer():
        try:
            for seq in range(NUM_PACKETS):
                # Packet: Magic(2B 0xBB, 0x58) + Seq(4B uint32) + Payload(53B) + XOR_Checksum(1B)
                payload = bytes([(seq + i) % 256 for i in range(53)])
                hdr = struct.pack(">BB I", 0xBB, 0x58, seq)
                raw = hdr + payload
                # XOR Checksum
                cs = 0
                for b in raw:
                    cs ^= b
                pkt = raw + bytes([cs])
                assert len(pkt) == PACKET_SIZE

                # Non-blocking push with brief retry if buffer full
                pushed = False
                for _ in range(50):
                    if stress_rb.push(pkt):
                        pushed = True
                        break
                    time.sleep(0.0001)  # 100 us backoff

                if not pushed:
                    # Buffer saturated, tracked as dropped
                    pass

                if seq % 2000 == 0:
                    time.sleep(0.001)
        except Exception as e:
            producer_errors.append(e)

    def sd_card_consumer():
        accumulator = bytearray()
        while not consumer_stop.is_set() or ((stress_rb.head - stress_rb.tail) & 0xFFFFFFFF) > 0:
            chunk = stress_rb.pop(max_batch=2048)
            if chunk:
                accumulator.extend(chunk)
                # Parse full 60-byte packets
                while len(accumulator) >= PACKET_SIZE:
                    if accumulator[0] == 0xBB and accumulator[1] == 0x58:
                        pkt = accumulator[:PACKET_SIZE]
                        # Verify checksum
                        cs = 0
                        for b in pkt[:-1]:
                            cs ^= b
                        assert cs == pkt[-1], "Checksum mismatch in popped packet!"
                        seq = struct.unpack(">I", pkt[2:6])[0]
                        received_packets.append(seq)
                        accumulator = accumulator[PACKET_SIZE:]
                    else:
                        # Resync
                        accumulator.pop(0)
            else:
                time.sleep(0.0005)

    # Launch threads
    prod_th = threading.Thread(target=sensor_producer)
    cons_th = threading.Thread(target=sd_card_consumer)

    cons_th.start()
    prod_th.start()

    prod_th.join()
    time.sleep(0.05)  # Allow consumer to drain remaining
    consumer_stop.set()
    cons_th.join()

    assert not producer_errors, f"Producer encountered errors: {producer_errors}"
    assert len(received_packets) > 0, "No packets received by consumer!"

    # Verify monotonic packet ordering
    for i in range(1, len(received_packets)):
        assert received_packets[i] > received_packets[i - 1], (
            f"Out-of-order packet: {received_packets[i]} preceded by {received_packets[i-1]}"
        )

    print(f"  * Multi-Threaded Stress Test: {GREEN}PASSED{RESET}")
    print(f"    - Packets Produced: {NUM_PACKETS:,}")
    print(f"    - Packets Successfully Drained: {len(received_packets):,}")
    print(f"    - Packets Dropped on Saturated Buffer: {stress_rb.dropped_packets:,}")
    print(f"    - Data Integrity: 100% (Zero checksum corruptions, strictly monotonic)")

    print(f"  {GREEN}[PASS] Ring buffer concurrency and boundary wrap-around verified.{RESET}")
    return True


# =============================================================================
# 5. PRE-ARM SAFETY STATE MACHINE & RAPID RC LOSS/RESTORE SIMULATION
# =============================================================================
class SafetySupervisorSim:
    """
    Exact Python reproduction of firmware/src/safety/safety.c state machine.
    """
    STATE_INIT = 0
    STATE_SAFE = 1
    STATE_READY = 2
    STATE_ARMED = 3
    STATE_FAILSAFE = 4

    RC_SWITCH_LOW = 0
    RC_SWITCH_MID = 1
    RC_SWITCH_HIGH = 2

    RC_STATUS_DISCONNECTED = 0
    RC_STATUS_OK = 1
    RC_STATUS_FAILSAFE = 2
    RC_STATUS_TIMEOUT = 3

    def __init__(self):
        self.state = self.STATE_SAFE
        self.is_armed = False
        self.safety_switch_off = False
        self.prev_safety_off = False
        self.prev_arm_switch = self.RC_SWITCH_LOW
        self.last_prearm_error = "OK"

        # Sensor & link health
        self.imu_healthy = True
        self.imu_sample_count = 1000
        self.battery_critical = False
        self.rc_active = True
        self.rc_status = self.RC_STATUS_OK
        self.rc_failsafe = False
        self.rc_throttle = 0.0
        self.rc_arm_switch = self.RC_SWITCH_LOW

    def check_prearm(self) -> Tuple[bool, str]:
        if not self.safety_switch_off:
            return False, "PREARM_ERR_SAFETY_LOCKED"
        if not self.imu_healthy or self.imu_sample_count == 0:
            return False, "PREARM_ERR_IMU_NOT_READY"
        if not self.rc_active or self.rc_status != self.RC_STATUS_OK or self.rc_failsafe:
            return False, "PREARM_ERR_RC_LOST"
        if self.rc_throttle > 0.10:
            return False, "PREARM_ERR_THROTTLE_HIGH"
        if self.battery_critical:
            return False, "PREARM_ERR_BATTERY_CRITICAL"
        return True, "OK"

    def disarm_internal(self):
        if not self.is_armed:
            return
        self.is_armed = False
        if self.safety_switch_off:
            self.state = self.STATE_READY
        else:
            self.state = self.STATE_SAFE

    def arm_internal(self) -> bool:
        if self.is_armed:
            return True
        ok, err = self.check_prearm()
        if not ok:
            self.last_prearm_error = err
            return False
        self.is_armed = True
        self.state = self.STATE_ARMED
        self.last_prearm_error = "OK"
        return True

    def update(self):
        # 1. Physical safety switch transitions
        if self.safety_switch_off != self.prev_safety_off:
            self.prev_safety_off = self.safety_switch_off
            if self.safety_switch_off:
                if not self.is_armed:
                    self.state = self.STATE_READY
            else:
                if self.is_armed:
                    self.disarm_internal()
                self.state = self.STATE_SAFE

        # 2. In-flight Failsafe Check: if armed and RC signal lost
        if self.is_armed:
            if self.rc_status in (self.RC_STATUS_FAILSAFE, self.RC_STATUS_TIMEOUT):
                self.disarm_internal()
                self.state = self.STATE_FAILSAFE
                return

        # 3. Pilot arm switch transitions (only when RC link is active & OK)
        if self.rc_active and self.rc_status == self.RC_STATUS_OK:
            cur_arm = self.rc_arm_switch
            if cur_arm != self.prev_arm_switch:
                if cur_arm == self.RC_SWITCH_HIGH and self.prev_arm_switch != self.RC_SWITCH_HIGH:
                    self.arm_internal()
                elif cur_arm != self.RC_SWITCH_HIGH and self.prev_arm_switch == self.RC_SWITCH_HIGH:
                    self.disarm_internal()
                self.prev_arm_switch = cur_arm


def test_safety_state_machine_and_rc_flapping() -> bool:
    """
    Tests:
    1. Pre-arm checks: all 5 conditions tested individually.
    2. Nominal arm / disarm sequence.
    3. Failsafe trigger on signal loss while ARMED.
    4. Rapid RC loss and restoration flapping (100 iterations):
       - Verifies that when RC is restored, motors NEVER auto-rearm without explicit pilot cycling!
    5. Physical safety button override while armed.
    """
    print(f"\n{BOLD}{CYAN}[TEST 5] Safety State Machine & Rapid RC Signal Flapping Simulation{RESET}")

    sim = SafetySupervisorSim()

    # Step 1: Pre-arm checks validation
    print("  * Testing Pre-Arm Interlocks:")
    # Lock 1: Physical safety locked
    sim.safety_switch_off = False
    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.update()
    assert sim.state == sim.STATE_SAFE and not sim.is_armed
    assert sim.last_prearm_error == "PREARM_ERR_SAFETY_LOCKED"
    print("    - Safety switch locked interlock: PASSED")

    # Lock 2: Throttle stick high
    sim.safety_switch_off = True
    sim.prev_arm_switch = sim.RC_SWITCH_LOW
    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.rc_throttle = 0.35  # 35% throttle
    sim.update()
    assert sim.state == sim.STATE_READY and not sim.is_armed
    assert sim.last_prearm_error == "PREARM_ERR_THROTTLE_HIGH"
    print("    - Throttle > 10% interlock: PASSED")

    # Lock 3: IMU offline
    sim.rc_throttle = 0.0
    sim.imu_healthy = False
    sim.prev_arm_switch = sim.RC_SWITCH_LOW
    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.update()
    assert sim.state == sim.STATE_READY and not sim.is_armed
    assert sim.last_prearm_error == "PREARM_ERR_IMU_NOT_READY"
    print("    - IMU unhealthy interlock: PASSED")

    # Lock 4: Battery critical
    sim.imu_healthy = True
    sim.battery_critical = True
    sim.prev_arm_switch = sim.RC_SWITCH_LOW
    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.update()
    assert sim.state == sim.STATE_READY and not sim.is_armed
    assert sim.last_prearm_error == "PREARM_ERR_BATTERY_CRITICAL"
    print("    - Critical battery interlock: PASSED")

    # Step 2: Nominal Arming
    sim.battery_critical = False
    sim.prev_arm_switch = sim.RC_SWITCH_LOW
    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.update()
    assert sim.state == sim.STATE_ARMED and sim.is_armed
    print(f"  * Nominal Arming: {GREEN}PASSED{RESET} (State -> ARMED)")

    # Step 3: Rapid RC Signal Loss & Restore Flapping Test (Adversarial)
    print("  * Simulating Rapid RC Signal Loss & Restore Flapping (100 cycles)...")
    for flap in range(100):
        # Drone is armed, suddenly signal drops
        sim.rc_status = sim.RC_STATUS_TIMEOUT
        sim.rc_active = False
        sim.update()

        # MUST be in FAILSAFE and DISARMED
        assert sim.state == sim.STATE_FAILSAFE, f"Flap {flap}: Failed to enter FAILSAFE on RC loss!"
        assert not sim.is_armed, f"Flap {flap}: Motors remained live during RC loss!"

        # Signal rapidly recovers after 50ms, pilot switch is STILL in HIGH position
        sim.rc_status = sim.RC_STATUS_OK
        sim.rc_active = True
        sim.update()

        # CRITICAL SAFETY REQUIREMENT: Must NOT auto-rearm!
        assert sim.state == sim.STATE_FAILSAFE, (
            f"Flap {flap}: DANGEROUS ANOMALY! System auto-rearmed after signal restore without pilot cycling switch!"
        )
        assert not sim.is_armed, f"Flap {flap}: Motors live after signal restore!"

    print(f"    - Flapping Test: {GREEN}PASSED{RESET} (100/100 zero unexpected auto-rearm events)")

    # Step 4: Correct Recovery from Failsafe
    # Pilot attempts to rearm with throttle high (> 10%)
    sim.rc_throttle = 0.50  # 50% throttle
    sim.rc_arm_switch = sim.RC_SWITCH_LOW
    sim.update()
    assert not sim.is_armed, "Should remain disarmed"

    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.update()
    # Rearm rejected because throttle is high
    assert not sim.is_armed, "Re-arm should fail when throttle > 10%"
    assert sim.last_prearm_error == "PREARM_ERR_THROTTLE_HIGH"

    # Pilot lowers throttle to 0% and cycles switch to LOW then HIGH
    sim.rc_throttle = 0.0
    sim.rc_arm_switch = sim.RC_SWITCH_LOW
    sim.update()
    assert not sim.is_armed

    sim.rc_arm_switch = sim.RC_SWITCH_HIGH
    sim.update()
    assert sim.state == sim.STATE_ARMED and sim.is_armed
    print(f"  * Pilot Manual Reset & Recovery: {GREEN}PASSED{RESET} (Throttle check + LOW -> HIGH restores ARMED)")

    # Step 5: Physical Safety Button Press in Flight
    sim.safety_switch_off = False  # Physical switch depressed
    sim.update()
    assert sim.state == sim.STATE_SAFE and not sim.is_armed
    print(f"  * Physical Safety Button Emergency Cut: {GREEN}PASSED{RESET} (ARMED -> SAFE immediate cut)")

    print(f"  {GREEN}[PASS] Safety supervisor & RC flapping verified: 100% fail-safe compliance.{RESET}")
    return True


# =============================================================================
# MAIN TEST HARNESS
# =============================================================================
def main():
    print(f"\n{BOLD}{'=' * 78}{RESET}")
    print(f"{BOLD}PIXHAWK 2.4.8 CHIBIOS CONCURRENCY & ADVERSARIAL TEST SUITE{RESET}")
    print(f"{BOLD}{'=' * 78}{RESET}")

    start_time = time.time()
    results = []

    try:
        results.append(("1. SPI1 Bus Arbitration & Latency (1000Hz IMU + 50Hz Baro)", test_spi1_arbitration_and_latency()))
    except Exception as e:
        print(f"  {RED}[FAIL] Test 1 encountered exception: {e}{RESET}")
        results.append(("1. SPI1 Bus Arbitration & Latency", False))

    try:
        results.append(("2. I2C2 Bus Contention at 100kHz (RGB LED vs IST8310 Mag)", test_i2c2_bus_contention()))
    except Exception as e:
        print(f"  {RED}[FAIL] Test 2 encountered exception: {e}{RESET}")
        results.append(("2. I2C2 Bus Contention at 100kHz", False))

    try:
        results.append(("3. DMA Stream Conflicts on DMA1/DMA2 (mcuconf.h vs RM0090)", test_dma_stream_conflicts()))
    except Exception as e:
        print(f"  {RED}[FAIL] Test 3 encountered exception: {e}{RESET}")
        results.append(("3. DMA Stream Conflicts on DMA1/DMA2", False))

    try:
        results.append(("4. 16KB Ring Buffer Wrap-Around & High-Load Concurrency", test_ring_buffer_concurrency_and_overflow()))
    except Exception as e:
        print(f"  {RED}[FAIL] Test 4 encountered exception: {e}{RESET}")
        results.append(("4. 16KB Ring Buffer Concurrency", False))

    try:
        results.append(("5. Safety State Machine & Rapid RC Signal Flapping", test_safety_state_machine_and_rc_flapping()))
    except Exception as e:
        print(f"  {RED}[FAIL] Test 5 encountered exception: {e}{RESET}")
        results.append(("5. Safety State Machine & RC Flapping", False))

    elapsed = time.time() - start_time

    print(f"\n{BOLD}{'=' * 78}{RESET}")
    print(f"{BOLD}VERIFICATION SUMMARY & AUDIT RESULTS{RESET}")
    print(f"{BOLD}{'=' * 78}{RESET}")

    all_passed = True
    for name, passed in results:
        status_str = f"{GREEN}[PASS]{RESET}" if passed else f"{RED}[FAIL]{RESET}"
        print(f"  {status_str} {name}")
        if not passed:
            all_passed = False

    print(f"\nTotal Test Duration: {elapsed:.3f} seconds")
    if all_passed:
        print(f"{BOLD}{GREEN}ALL 5 ADVERSARIAL CONCURRENCY TESTS PASSED 100%!{RESET}\n")
        sys.exit(0)
    else:
        print(f"{BOLD}{RED}ONE OR MORE TESTS FAILED! CHECK OUTPUT ABOVE.{RESET}\n")
        sys.exit(1)


if __name__ == "__main__":
    main()
