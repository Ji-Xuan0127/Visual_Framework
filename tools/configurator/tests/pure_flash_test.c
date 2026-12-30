/* 纯内存 W25Q64JV 模型，永远不会访问实际设备。 */
#include "bsp_w25q64jv.h"
#include "drv_ospi.h"
#include <assert.h>
#include <string.h>

static OCTOSPI_TypeDef hw;
static MDMA_HandleTypeDef mdma;
OSPI_HandleTypeDef hospi2 = {
    .Instance=&hw, .hmdma=&mdma, .State=HAL_OSPI_STATE_READY,
    .Init.ClockPrescaler=2, .Init.ChipSelectHighTime=1
};
static uint8_t flash[W25Q64_CAPACITY], status;
static uint8_t id[] = {0xef,0x40,0x17};
static OSPI_RegularCmdTypeDef cmd;
static unsigned writes, erases, remaps, callbacks;
static bool protect;

uint32_t HAL_OSPI_GetState(const OSPI_HandleTypeDef *h) { return h->State; }
HAL_StatusTypeDef HAL_OSPI_DeInit(OSPI_HandleTypeDef *h)
{
    h->State = HAL_OSPI_STATE_RESET;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Init(OSPI_HandleTypeDef *h)
{
    assert(h->State == HAL_OSPI_STATE_RESET && h->Init.ClockPrescaler == 8 && h->Init.ChipSelectHighTime == 4);
    h->State = HAL_OSPI_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_SetTimeout(OSPI_HandleTypeDef *h, uint32_t timeout)
{
    h->Timeout = timeout;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPIM_Config(OSPI_HandleTypeDef *h, OSPIM_CfgTypeDef *cfg, uint32_t timeout)
{
    assert(h == &hospi2 && cfg->ClkPort == 1 && cfg->NCSPort == 1 && timeout);
    ++remaps;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Command(OSPI_HandleTypeDef *h, OSPI_RegularCmdTypeDef *c, uint32_t timeout)
{
    assert(h->State == HAL_OSPI_STATE_READY && timeout && c->InstructionMode == HAL_OSPI_INSTRUCTION_1_LINE);
    assert(c->Address < W25Q64_CAPACITY && c->NbData <= W25Q64_CAPACITY - c->Address);
    cmd = *c;
    if (cmd.NbData) {
        h->State = HAL_OSPI_STATE_CMD_CFG;
        return HAL_OK;
    }
    if (cmd.Instruction == 6) status = 2;
    else {
        assert(status == 2);
        uint32_t size = 0;
        switch (cmd.Instruction) {
        case 0x20: size = 4096; break;
        case 0x52: size = 32768; break;
        case 0xd8: size = 65536; break;
        case 0xc7: size = W25Q64_CAPACITY; break;
        default: assert(0);
        }
        assert(cmd.Address % size == 0);
        assert(cmd.AddressMode == (size == W25Q64_CAPACITY ? HAL_OSPI_ADDRESS_NONE : HAL_OSPI_ADDRESS_1_LINE));
        if (!protect) memset(flash + cmd.Address, 0xff, size);
        status = 0;
        ++erases;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Receive(OSPI_HandleTypeDef *h, uint8_t *dst, uint32_t timeout)
{
    assert(h->State == HAL_OSPI_STATE_CMD_CFG && timeout);
    switch (cmd.Instruction) {
    case 0x9f: assert(cmd.NbData == 3); memcpy(dst, id, 3); break;
    case 0x05: assert(cmd.NbData == 1); *dst = status; break;
    case 0x03: memcpy(dst, flash + cmd.Address, cmd.NbData); break;
    default: assert(0);
    }
    h->State = HAL_OSPI_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Transmit(OSPI_HandleTypeDef *h, uint8_t *src, uint32_t timeout)
{
    assert(h->State == HAL_OSPI_STATE_CMD_CFG && status == 2 && timeout);
    assert(cmd.Instruction == 2 && cmd.Address % 256 + cmd.NbData <= 256);
    for (size_t i=0; i<cmd.NbData; ++i) flash[cmd.Address+i] &= src[i];
    status = 0;
    ++writes;
    h->State = HAL_OSPI_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Receive_DMA(OSPI_HandleTypeDef *h, uint8_t *dst)
{
    assert(HAL_OSPI_Receive(h, dst, 10) == HAL_OK);
    HAL_OSPI_RxCpltCallback(h);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Transmit_DMA(OSPI_HandleTypeDef *h, uint8_t *src)
{
    assert(HAL_OSPI_Transmit(h, src, 10) == HAL_OK);
    HAL_OSPI_TxCpltCallback(h);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_AutoPolling_IT(OSPI_HandleTypeDef *h, const OSPI_AutoPollingTypeDef *cfg)
{
    assert(h->State == HAL_OSPI_STATE_CMD_CFG && cmd.Instruction == 5 && cfg->Mask == 1);
    h->State = HAL_OSPI_STATE_BUSY_AUTO_POLLING;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_MemoryMapped(OSPI_HandleTypeDef *h, const OSPI_MemoryMappedTypeDef *cfg)
{
    assert(h->State == HAL_OSPI_STATE_CMD_CFG && cfg && cmd.Instruction == 3 && !status);
    h->State = HAL_OSPI_STATE_BUSY_MEM_MAPPED;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Abort(OSPI_HandleTypeDef *h)
{
    h->State = HAL_OSPI_STATE_READY;
    return HAL_OK;
}
static void match(void) { ++callbacks; }
static void data_done(uint8_t *data) { assert(data); ++callbacks; }
static w25q64_state_t finish(void)
{
    assert(w25q64_poll() == W25Q64_BUSY && hospi2.State == HAL_OSPI_STATE_BUSY_AUTO_POLLING);
    hospi2.State = HAL_OSPI_STATE_READY;
    HAL_OSPI_StatusMatchCallback(&hospi2);
    for (unsigned i=0; i<=W25Q64_CAPACITY / W25Q64_PAGE_SIZE; ++i) {
        w25q64_state_t s = w25q64_poll();
        if (s != W25Q64_BUSY) return s;
    }
    assert(0);
    return W25Q64_ERROR;
}

void test_flash(void)
{
    assert(!writes && !erases);
    id[2] = 0;
    assert(!w25q64_init());
    id[2] = 0x17;
    assert(w25q64_init() && remaps == 1 && !writes && !erases);
    assert(OSPI_Init(&hospi2, match, data_done, data_done));
    const uint8_t src[] = {1,2,3,4};
    uint8_t dst[4] = {0};
    assert(!w25q64_read(UINT32_MAX, dst, 1) && !w25q64_read(W25Q64_CAPACITY-1, dst, 2));
    assert(!w25q64_program(0, src, 4) && !w25q64_erase_sector(1));
    assert(w25q64_erase_sector(0) && w25q64_program(254, src, 4) && writes == 2);
    assert(w25q64_read(254, dst, 4) && !memcmp(src, dst, 4));
    assert(!w25q64_program_start(254, src, 4));
    assert(w25q64_program_start(0, src, 4) && !w25q64_read(0, dst, 4));
    assert(w25q64_poll() == W25Q64_BUSY && finish() == W25Q64_DONE);
    memset(dst, 0, sizeof dst);
    assert(w25q64_read_start(0, dst, 4) && w25q64_poll() == W25Q64_DONE && !memcmp(src, dst, 4));
    assert(callbacks == 3);
    assert(!w25q64_read_start(0, dst, OSPI_BUFFER_SIZE+1));
    assert((uintptr_t)w25q64_map() == OCTOSPI2_BASE);
    assert(!w25q64_erase_sector(0) && !w25q64_read(0, dst, 1) && w25q64_unmap());
    assert(!w25q64_erase_start(4096, W25Q64_ERASE_32K) && !w25q64_erase_start(1, W25Q64_ERASE_CHIP));
    protect = true;
    assert(w25q64_erase_start(0, W25Q64_ERASE_4K) && finish() == W25Q64_ERROR);
    protect = false;
    assert(w25q64_erase_start(0, W25Q64_ERASE_32K) && finish() == W25Q64_DONE);
    assert(w25q64_erase_start(0, W25Q64_ERASE_64K) && finish() == W25Q64_DONE);
    assert(w25q64_erase_start(0, W25Q64_ERASE_CHIP) && finish() == W25Q64_DONE);
    assert(w25q64_erase_start(0, W25Q64_ERASE_4K));
    HAL_Delay(501);
    assert(w25q64_poll() == W25Q64_ERROR && hospi2.State == HAL_OSPI_STATE_READY);
}
