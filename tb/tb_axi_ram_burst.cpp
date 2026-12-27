//-----------------------------------------------------------------------------
// tb_axi_ram_burst.cpp - Testbench for AXI4 RAM with burst support
//-----------------------------------------------------------------------------
#include "Vaxi_ram.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>

Vaxi_ram *dut;
uint64_t sim_time = 0;

void tick() {
    dut->clk = 0;
    dut->eval();
    sim_time++;
    dut->clk = 1;
    dut->eval();
    sim_time++;
}

void reset() {
    dut->rst_n = 0;
    for (int i = 0; i < 5; i++) tick();
    dut->rst_n = 1;
    tick();
}

// Single write (burst len = 1)
void axi_write(uint32_t addr, uint64_t data) {
    // Address phase
    dut->s_axi_awaddr = addr;
    dut->s_axi_awlen = 0;  // 1 beat
    dut->s_axi_awsize = 3; // 8 bytes
    dut->s_axi_awburst = 1; // INCR
    dut->s_axi_awvalid = 1;
    
    while (!dut->s_axi_awready) tick();
    tick();
    dut->s_axi_awvalid = 0;
    
    // Data phase
    dut->s_axi_wdata = data;
    dut->s_axi_wstrb = 0xFF;
    dut->s_axi_wlast = 1;
    dut->s_axi_wvalid = 1;
    
    while (!dut->s_axi_wready) tick();
    tick();
    dut->s_axi_wvalid = 0;
    dut->s_axi_wlast = 0;
    
    // Response phase
    dut->s_axi_bready = 1;
    while (!dut->s_axi_bvalid) tick();
    tick();
    dut->s_axi_bready = 0;
}

// Single read (burst len = 1)
uint64_t axi_read(uint32_t addr) {
    // Address phase
    dut->s_axi_araddr = addr;
    dut->s_axi_arlen = 0;  // 1 beat
    dut->s_axi_arsize = 3; // 8 bytes
    dut->s_axi_arburst = 1; // INCR
    dut->s_axi_arvalid = 1;
    
    while (!dut->s_axi_arready) tick();
    tick();
    dut->s_axi_arvalid = 0;
    
    // Data phase
    dut->s_axi_rready = 1;
    while (!dut->s_axi_rvalid) tick();
    uint64_t data = dut->s_axi_rdata;
    tick();
    dut->s_axi_rready = 0;
    
    return data;
}

// Burst write
void axi_write_burst(uint32_t addr, uint64_t *data, int len) {
    // Address phase
    dut->s_axi_awaddr = addr;
    dut->s_axi_awlen = len - 1;  // len-1
    dut->s_axi_awsize = 3; // 8 bytes
    dut->s_axi_awburst = 1; // INCR
    dut->s_axi_awvalid = 1;
    
    while (!dut->s_axi_awready) tick();
    tick();
    dut->s_axi_awvalid = 0;
    
    // Data phase - multiple beats
    for (int i = 0; i < len; i++) {
        dut->s_axi_wdata = data[i];
        dut->s_axi_wstrb = 0xFF;
        dut->s_axi_wlast = (i == len - 1);
        dut->s_axi_wvalid = 1;
        
        while (!dut->s_axi_wready) tick();
        tick();
    }
    dut->s_axi_wvalid = 0;
    dut->s_axi_wlast = 0;
    
    // Response phase
    dut->s_axi_bready = 1;
    while (!dut->s_axi_bvalid) tick();
    tick();
    dut->s_axi_bready = 0;
}

// Burst read
void axi_read_burst(uint32_t addr, uint64_t *data, int len) {
    // Address phase
    dut->s_axi_araddr = addr;
    dut->s_axi_arlen = len - 1;
    dut->s_axi_arsize = 3;
    dut->s_axi_arburst = 1;
    dut->s_axi_arvalid = 1;
    
    while (!dut->s_axi_arready) tick();
    tick();
    dut->s_axi_arvalid = 0;
    
    // Data phase - multiple beats
    dut->s_axi_rready = 1;
    for (int i = 0; i < len; i++) {
        while (!dut->s_axi_rvalid) tick();
        data[i] = dut->s_axi_rdata;
        tick();
    }
    dut->s_axi_rready = 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vaxi_ram;
    
    printf("=== AXI RAM Burst Testbench ===\n\n");
    
    reset();
    
    int pass = 0, fail = 0;
    
    //-------------------------------------------------------------------------
    // Test 1: Single write/read
    //-------------------------------------------------------------------------
    printf("Test 1: Single write/read... ");
    axi_write(0x100, 0xDEADBEEF12345678ULL);
    uint64_t val = axi_read(0x100);
    if (val == 0xDEADBEEF12345678ULL) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        printf("\033[31mFAIL\033[0m (got 0x%016lx)\n", val);
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 2: Burst write (4 beats = 32 bytes)
    //-------------------------------------------------------------------------
    printf("Test 2: Burst write (4 beats)... ");
    uint64_t wr_data[4] = {0x1111111111111111ULL, 0x2222222222222222ULL,
                           0x3333333333333333ULL, 0x4444444444444444ULL};
    axi_write_burst(0x200, wr_data, 4);
    
    // Verify with single reads
    bool ok = true;
    for (int i = 0; i < 4; i++) {
        uint64_t rd = axi_read(0x200 + i * 8);
        if (rd != wr_data[i]) {
            printf("\033[31mFAIL\033[0m at beat %d (got 0x%016lx, exp 0x%016lx)\n", 
                   i, rd, wr_data[i]);
            ok = false;
            break;
        }
    }
    if (ok) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 3: Burst read (4 beats)
    //-------------------------------------------------------------------------
    printf("Test 3: Burst read (4 beats)... ");
    uint64_t rd_data[4];
    axi_read_burst(0x200, rd_data, 4);
    
    ok = true;
    for (int i = 0; i < 4; i++) {
        if (rd_data[i] != wr_data[i]) {
            printf("\033[31mFAIL\033[0m at beat %d (got 0x%016lx, exp 0x%016lx)\n",
                   i, rd_data[i], wr_data[i]);
            ok = false;
            break;
        }
    }
    if (ok) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 4: Burst write/read (8 beats = 64 bytes = 1 cache line)
    //-------------------------------------------------------------------------
    printf("Test 4: Burst 8 beats (64 bytes)... ");
    uint64_t wr8[8], rd8[8];
    for (int i = 0; i < 8; i++) wr8[i] = 0xCAFE000000000000ULL | i;
    
    axi_write_burst(0x300, wr8, 8);
    axi_read_burst(0x300, rd8, 8);
    
    ok = true;
    for (int i = 0; i < 8; i++) {
        if (rd8[i] != wr8[i]) {
            printf("\033[31mFAIL\033[0m at beat %d\n", i);
            ok = false;
            break;
        }
    }
    if (ok) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 5: Large burst (16 beats = 128 bytes)
    //-------------------------------------------------------------------------
    printf("Test 5: Burst 16 beats (128 bytes)... ");
    uint64_t wr16[16], rd16[16];
    for (int i = 0; i < 16; i++) wr16[i] = 0xBEEF000000000000ULL | (i << 8) | i;
    
    axi_write_burst(0x400, wr16, 16);
    axi_read_burst(0x400, rd16, 16);
    
    ok = true;
    for (int i = 0; i < 16; i++) {
        if (rd16[i] != wr16[i]) {
            printf("\033[31mFAIL\033[0m at beat %d\n", i);
            ok = false;
            break;
        }
    }
    if (ok) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 6: Burst 2 beats (16 bytes)
    //-------------------------------------------------------------------------
    printf("Test 6: Burst 2 beats (16 bytes)... ");
    uint64_t wr2[2] = {0xAAAAAAAAAAAAAAAAULL, 0xBBBBBBBBBBBBBBBBULL};
    uint64_t rd2[2];
    axi_write_burst(0x500, wr2, 2);
    axi_read_burst(0x500, rd2, 2);
    if (rd2[0] == wr2[0] && rd2[1] == wr2[1]) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        printf("\033[31mFAIL\033[0m\n");
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 7: Burst 3 beats (24 bytes - odd number)
    //-------------------------------------------------------------------------
    printf("Test 7: Burst 3 beats (24 bytes)... ");
    uint64_t wr3[3] = {0x1111111111111111ULL, 0x2222222222222222ULL, 0x3333333333333333ULL};
    uint64_t rd3[3];
    axi_write_burst(0x600, wr3, 3);
    axi_read_burst(0x600, rd3, 3);
    ok = true;
    for (int i = 0; i < 3; i++) {
        if (rd3[i] != wr3[i]) { ok = false; break; }
    }
    if (ok) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        printf("\033[31mFAIL\033[0m\n");
        fail++;
    }
    
    //-------------------------------------------------------------------------
    // Test 8: Max burst (256 beats = 2KB - if supported)
    //-------------------------------------------------------------------------
    printf("Test 8: Burst 32 beats (256 bytes)... ");
    uint64_t wr32[32], rd32[32];
    for (int i = 0; i < 32; i++) wr32[i] = 0xDEAD000000000000ULL | i;
    axi_write_burst(0x700, wr32, 32);
    axi_read_burst(0x700, rd32, 32);
    ok = true;
    for (int i = 0; i < 32; i++) {
        if (rd32[i] != wr32[i]) { ok = false; break; }
    }
    if (ok) {
        printf("\033[32mPASS\033[0m\n");
        pass++;
    } else {
        printf("\033[31mFAIL\033[0m\n");
        fail++;
    }

    //-------------------------------------------------------------------------
    printf("\n=== Results: %d passed, %d failed ===\n", pass, fail);
    
    delete dut;
    return fail > 0 ? 1 : 0;
}
