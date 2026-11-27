# NEXA camera interface - regression report

- simulator: questa
- run time: 705 s

## Scenarios: 36 / 36 pass (testbench PASS and Python model agrees)

| scenario | testbench | python model | frames checked | words checked | time |
|---|---|---|---|---|---|
| fmt0_vsync_blank1_href_active1 | PASS | OK | 33 | 2937 | 16.1s |
| fmt0_vsync_blank0_href_active1 | PASS | OK | 33 | 2937 | 10.1s |
| fmt0_vsync_blank1_href_active0 | PASS | OK | 33 | 2937 | 9.5s |
| fmt0_vsync_blank0_href_active0 | PASS | OK | 33 | 2937 | 8.1s |
| fmt1_vsync_blank1_href_active1 | PASS | OK | 33 | 2937 | 9.1s |
| fmt1_vsync_blank0_href_active1 | PASS | OK | 33 | 2937 | 10.8s |
| fmt1_vsync_blank1_href_active0 | PASS | OK | 33 | 2937 | 10.6s |
| fmt1_vsync_blank0_href_active0 | PASS | OK | 33 | 2937 | 11.1s |
| fmt2_vsync_blank1_href_active1 | PASS | OK | 33 | 5777 | 10.4s |
| fmt2_vsync_blank0_href_active1 | PASS | OK | 33 | 5777 | 9.8s |
| fmt2_vsync_blank1_href_active0 | PASS | OK | 33 | 5777 | 14.7s |
| fmt2_vsync_blank0_href_active0 | PASS | OK | 33 | 5777 | 23.6s |
| fmt0_clk50_pclk100 | PASS | OK | 33 | 2937 | 13.2s |
| fmt0_clk100_pclk25 | PASS | OK | 33 | 2937 | 8.9s |
| fmt0_clk50_pclk_odd | PASS | OK | 33 | 2937 | 8.0s |
| fmt0_clk_eq_pclk | PASS | OK | 33 | 2937 | 7.8s |
| fmt1_clk50_pclk100 | PASS | OK | 33 | 2937 | 8.5s |
| fmt1_clk100_pclk25 | PASS | OK | 33 | 2937 | 9.3s |
| fmt1_clk50_pclk_odd | PASS | OK | 33 | 2937 | 9.3s |
| fmt1_clk_eq_pclk | PASS | OK | 33 | 2937 | 8.5s |
| fmt2_clk50_pclk100 | PASS | OK | 33 | 5777 | 9.0s |
| fmt2_clk100_pclk25 | PASS | OK | 33 | 5777 | 12.8s |
| fmt2_clk50_pclk_odd | PASS | OK | 33 | 5777 | 9.8s |
| fmt2_clk_eq_pclk | PASS | OK | 33 | 5777 | 9.7s |
| fmt0_fifo_addr_w3 | PASS | OK | 33 | 2713 | 7.2s |
| fmt1_fifo_addr_w3 | PASS | OK | 33 | 2713 | 8.0s |
| fmt2_fifo_addr_w3 | PASS | OK | 33 | 5198 | 8.3s |
| fmt0_fifo_addr_w4 | PASS | OK | 33 | 2860 | 6.9s |
| fmt1_fifo_addr_w4 | PASS | OK | 33 | 2860 | 8.3s |
| fmt2_fifo_addr_w4 | PASS | OK | 33 | 5413 | 10.0s |
| fmt0_fifo_addr_w8 | PASS | OK | 33 | 3127 | 7.9s |
| fmt1_fifo_addr_w8 | PASS | OK | 33 | 3127 | 8.6s |
| fmt2_fifo_addr_w8 | PASS | OK | 33 | 5977 | 12.9s |
| fmt0_raw_X_regs | PASS | OK | 33 | 2937 | 13.5s |
| fmt1_raw_X_regs | PASS | OK | 33 | 2937 | 14.0s |
| fmt2_raw_X_regs | PASS | OK | 33 | 5777 | 16.4s |

## Fault injection: 18 / 18 injected bugs caught

| injected bug | result | detected by | first message |
|---|---|---|---|
| M01 YUYV keeps the chroma bytes | CAUGHT | testbench + python model | FAIL C4 word: got 0x1d195ae9 expected 0x74956c76 |
| M02 partial last word padded with ones | CAUGHT | testbench + python model | FAIL C4 word: got 0xffff8a79 expected 0x00008a79 |
| M03 capture ignores EN | CAUGHT | testbench + python model | FAIL C3 STATUS idle: got 0x00000012 expected 0x00000000 |
| M04 SIZE_ERR compare disabled | CAUGHT | testbench | FAIL C6 SIZE_ERR + DONE: got 0x00000002 expected 0x0000000a |
| M05 W1C clears DONE on any write | CAUGHT | testbench | FAIL C6 clearing SIZE_ERR keeps DONE: got 0x00000000 expected 0x00000002 |
| M06 FRAME_CNT never increments | CAUGHT | testbench | FAIL C4 FRAME_CNT: got 0x00000000 expected 0x00000001 |
| M07 DATA reads FIFO in stream mode | CAUGHT | testbench | FAIL C9 DATA reads 0 in stream mode: got 0x42d7db0a expected 0x00000000 |
| M08 overflow flag never set | CAUGHT | testbench | FAIL C10 DONE + OVERFLOW (no SIZE_ERR): got 0x00000002 expected 0x00000006 |
| M09 EXP_PIX ignores wstrb[1] | CAUGHT | testbench | FAIL C2 EXP strb[0]: got 0x000f5678 expected 0x000fff78 |
| M10 LAST flag never set | CAUGHT | testbench + python model | FAIL C4 word: DATA_LAST wrong at word 17 |
| M11 irq ignores IRQ_EN | CAUGHT | testbench | FAIL C7 irq stays low with IRQ_EN = 0: got 0x00000001 expected 0x00000000 |
| M12 pixel lane order reversed | CAUGHT | testbench + python model | FAIL C4 word: got 0xcc60cd74 expected 0x74cd60cc |
| M13 EN not cleared after one frame | CAUGHT | testbench + python model | FAIL C4 EN self-cleared: got 0x00000009 expected 0x00000008 |
| M14 capture may start mid-frame | CAUGHT | testbench + python model | FAIL C5 no partial frame captured: got 0x0000001a expected 0x00000000 |
| M15 RGB565 byte order swapped | CAUGHT | testbench + python model | FAIL C4 word: got 0x3726be3e expected 0x26373ebe |
| M16 EXP_PIX reset value wrong | CAUGHT | testbench | FAIL C1 EXP_PIX default: got 0x00000001 expected 0x00000046 |
| M17 SIZE_ERR W1C also clears OVERFLOW | CAUGHT | testbench | FAIL C10 OVERFLOW survives clearing other flags: got 0x00000000 expected 0x00000004 |
| M18 pixel counter truncated to 10 bits | CAUGHT | testbench | FAIL C13 flags (no SIZE_ERR, no OVF): got 0x0000000a expected 0x00000002 |
