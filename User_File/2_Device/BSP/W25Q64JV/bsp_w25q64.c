/* dm02_test_pure / bsp_w25q64jv 的 C 实现与原版同步接口。 */
#include "bsp_w25q64jv.h"

#include "drv_ospi.h"
#include <string.h>

/* W25Q64JV 标准 SPI 指令，避免修改非易失 QE 位。0x03 普通读取使用 30 MHz。 */
enum {
    CMD_READ_ID = 0x9F,
    CMD_STATUS = 0x05,
    CMD_READ = 0x03,
    CMD_WRITE_ENABLE = 0x06,
    CMD_PROGRAM = 0x02,
    CMD_ERASE_SECTOR = 0x20,
    CMD_ERASE_32K = 0x52,
    CMD_ERASE_64K = 0xD8,
    CMD_ERASE_CHIP = 0xC7,
    STATUS_BUSY = 1U,
    STATUS_WRITE_ENABLE = 2U,
    IO_TIMEOUT_MS = 10U,
    PROGRAM_TIMEOUT_MS = 10U,
    ERASE_TIMEOUT_MS = 500U
};

static bool initialized, mapped;
static struct {
    enum { IDLE, DMA_READ, DMA_WRITE, POLLING, VERIFY, DONE, FAILED } phase;
    uint32_t start, timeout, address, remaining, errors;
    uint8_t *dst;
    bool erase;
} job;

static bool running(void)
{
    return job.phase >= DMA_READ && job.phase <= VERIFY;
}

static OSPI_RegularCmdTypeDef make_command(uint8_t opcode, uint32_t address, uint32_t length)
{
    const bool addressed = opcode == CMD_READ || opcode == CMD_PROGRAM ||
                           opcode == CMD_ERASE_SECTOR || opcode == CMD_ERASE_32K || opcode == CMD_ERASE_64K;
    return (OSPI_RegularCmdTypeDef){
        .OperationType = HAL_OSPI_OPTYPE_COMMON_CFG,
        .FlashId = HAL_OSPI_FLASH_ID_1,
        .Instruction = opcode,
        .InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE,
        .InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS,
        .Address = address,
        .AddressMode = addressed ? HAL_OSPI_ADDRESS_1_LINE : HAL_OSPI_ADDRESS_NONE,
        .AddressSize = HAL_OSPI_ADDRESS_24_BITS,
        .DataMode = length != 0U ? HAL_OSPI_DATA_1_LINE : HAL_OSPI_DATA_NONE,
        .NbData = length,
        .SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD
    };
}

static bool command(uint8_t opcode, uint32_t address, uint32_t length)
{
    OSPI_RegularCmdTypeDef cmd = make_command(opcode, address, length);
    return HAL_OSPI_Command(&hospi2, &cmd, IO_TIMEOUT_MS) == HAL_OK;
}

static bool receive(uint8_t opcode, uint32_t address, uint8_t *data, uint32_t length)
{
    return command(opcode, address, length) &&
           HAL_OSPI_Receive(&hospi2, data, IO_TIMEOUT_MS) == HAL_OK;
}

static bool wait_ready(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    do {
        uint8_t status;
        if (!receive(CMD_STATUS, 0, &status, 1)) {
            return false;
        }
        if ((status & STATUS_BUSY) == 0U) {
            return true;
        }
    } while ((uint32_t)(HAL_GetTick() - start) < timeout_ms);
    return false;
}

static bool write_enable(void)
{
    /* 每次完成页编程或扇区擦除，芯片都会自动清除 WEL，必须重新置位并检查。 */
    uint8_t status;
    return wait_ready(IO_TIMEOUT_MS) &&
           command(CMD_WRITE_ENABLE, 0, 0) &&
           receive(CMD_STATUS, 0, &status, 1) &&
           (status & (STATUS_WRITE_ENABLE | STATUS_BUSY)) == STATUS_WRITE_ENABLE;
}

static bool valid_range(uint32_t address, size_t length)
{
    /* 使用减法判界，避免 address + length 溢出后绕回低地址。 */
    return initialized && !mapped && !running() && length != 0U && address < W25Q64_CAPACITY &&
           length <= W25Q64_CAPACITY - address;
}

static bool configure_bus(void)
{
    if (HAL_OSPI_GetState(&hospi2) != HAL_OSPI_STATE_READY) return false;
    /* Pure 的四线快速读取默认 120 MHz。03h 单线读取限速 50 MHz。 */
    if (hospi2.Init.ClockPrescaler != 8 || hospi2.Init.ChipSelectHighTime != 4) {
        OSPIM_CfgTypeDef pins = { .ClkPort = 1, .NCSPort = 1, .IOLowPort = HAL_OSPIM_IOPORT_1_LOW };
        if (HAL_OSPI_DeInit(&hospi2) != HAL_OK) return false;
        hospi2.Init.ClockPrescaler = 8;
        hospi2.Init.ChipSelectHighTime = 4;
        if (HAL_OSPI_Init(&hospi2) != HAL_OK ||
            HAL_OSPIM_Config(&hospi2, &pins, IO_TIMEOUT_MS) != HAL_OK) return false;
    }
    if (HAL_OSPI_SetTimeout(&hospi2, IO_TIMEOUT_MS) != HAL_OK) return false;
    return OSPI2_Manage_Object.OSPI_Handler == &hospi2 || OSPI_Init(&hospi2, NULL, NULL, NULL);
}

bool w25q64_init(void)
{
    if (mapped || running()) return false;
    job.phase = IDLE;
    uint8_t id[3];
    initialized = configure_bus() && wait_ready(ERASE_TIMEOUT_MS) &&
                  receive(CMD_READ_ID, 0, id, sizeof id) &&
                  id[0] == 0xEF && id[1] == 0x40 && id[2] == 0x17;
    return initialized;
}

bool w25q64_read(uint32_t address, uint8_t *data, size_t length)
{
    if (data == NULL || !valid_range(address, length) || !wait_ready(IO_TIMEOUT_MS)) {
        return false;
    }
    /* 分块传输，每次 HAL 调用的超时都只覆盖一小块。 */
    while (length > 0U) {
        const uint32_t chunk = length > W25Q64_PAGE_SIZE ? W25Q64_PAGE_SIZE : (uint32_t)length;
        if (!receive(CMD_READ, address, data, chunk)) {
            return false;
        }
        address += chunk;
        data += chunk;
        length -= chunk;
    }
    return true;
}

static w25q64_state_t fail(void)
{
    if (HAL_OSPI_GetState(&hospi2) != HAL_OSPI_STATE_READY) {
        __HAL_OSPI_DISABLE_IT(&hospi2, HAL_OSPI_IT_SM | HAL_OSPI_IT_TE | HAL_OSPI_IT_TC);
        (void)HAL_OSPI_Abort(&hospi2);
    }
    job.phase = FAILED;
    return W25Q64_ERROR;
}

static bool start_polling(void)
{
    OSPI_AutoPollingTypeDef cfg = {
        .Match = 0, .Mask = STATUS_BUSY, .MatchMode = HAL_OSPI_MATCH_MODE_AND,
        .Interval = 0x100, .AutomaticStop = HAL_OSPI_AUTOMATIC_STOP_ENABLE
    };
    job.phase = POLLING;
    job.start = HAL_GetTick();
    if (!command(CMD_STATUS, 0, 1) || OSPI_Auto_Polling(&hospi2, &cfg) != HAL_OK) {
        fail();
        return false;
    }
    return true;
}

bool w25q64_erase_start(uint32_t address, w25q64_erase_t size)
{
    uint8_t opcode;
    uint32_t timeout;
    switch (size) {
    case W25Q64_ERASE_4K:   opcode = CMD_ERASE_SECTOR; timeout = ERASE_TIMEOUT_MS; break;
    case W25Q64_ERASE_32K:  opcode = CMD_ERASE_32K; timeout = 2000; break;
    case W25Q64_ERASE_64K:  opcode = CMD_ERASE_64K; timeout = 2500; break;
    case W25Q64_ERASE_CHIP: opcode = CMD_ERASE_CHIP; timeout = 110000; break;
    default: return false;
    }
    if (!valid_range(address, size) || address % size || !write_enable() ||
        !command(opcode, address, 0)) return false;
    job.errors = OSPI2_Manage_Object.error_count;
    job.erase = true;
    job.address = address;
    job.remaining = size;
    job.timeout = timeout;
    return start_polling();
}

static bool start_dma(uint32_t address, uint8_t *dst, size_t length)
{
    job.start = HAL_GetTick();
    job.errors = OSPI2_Manage_Object.error_count;
    job.address = address;
    job.remaining = (uint32_t)length;
    job.dst = dst;
    job.erase = false;
    job.timeout = IO_TIMEOUT_MS;
    job.phase = dst ? DMA_READ : DMA_WRITE;
    OSPI_RegularCmdTypeDef cmd = make_command(dst ? CMD_READ : CMD_PROGRAM, address, (uint32_t)length);
    HAL_StatusTypeDef result = dst ? OSPI_Command_Receive_Data(&hospi2, &cmd)
                                   : OSPI_Command_Transmit_Data(&hospi2, &cmd);
    if (result != HAL_OK) fail();
    return result == HAL_OK;
}

bool w25q64_read_start(uint32_t address, uint8_t *dst, size_t length)
{
    return dst && valid_range(address, length) && length <= OSPI_BUFFER_SIZE &&
           wait_ready(IO_TIMEOUT_MS) && start_dma(address, dst, length);
}

bool w25q64_program_start(uint32_t address, const uint8_t *src, size_t length)
{
    uint8_t old[W25Q64_PAGE_SIZE];
    if (!src || length > W25Q64_PAGE_SIZE - address % W25Q64_PAGE_SIZE ||
        !w25q64_read(address, old, length)) return false;
    for (size_t i = 0; i < length; ++i) {
        if ((old[i] & src[i]) != src[i]) return false;
    }
    if (!write_enable()) return false;
    memmove(OSPI2_Manage_Object.Tx_Buffer, src, length);
    return start_dma(address, NULL, length);
}

w25q64_state_t w25q64_poll(void)
{
    if (!running()) return job.phase == DONE ? W25Q64_DONE :
                          job.phase == FAILED ? W25Q64_ERROR : W25Q64_IDLE;
    if (job.errors != OSPI2_Manage_Object.error_count) return fail();
    if (HAL_OSPI_GetState(&hospi2) != HAL_OSPI_STATE_READY) {
        if ((uint32_t)(HAL_GetTick() - job.start) >= job.timeout) return fail();
        return W25Q64_BUSY;
    }
    if (job.phase == DMA_READ) {
        memmove(job.dst, OSPI2_Manage_Object.Rx_Buffer, job.remaining);
    } else if (job.phase == DMA_WRITE) {
        job.timeout = PROGRAM_TIMEOUT_MS;
        return start_polling() ? W25Q64_BUSY : W25Q64_ERROR;
    } else {
        /* 一次只校验一页，整片擦除也不阻塞主循环或长时间占用总线。 */
        job.phase = VERIFY;
        uint8_t page[W25Q64_PAGE_SIZE];
        uint32_t n = job.remaining > sizeof page ? sizeof page : job.remaining;
        if (!receive(CMD_READ, job.address, page, n)) return fail();
        for (uint32_t i = 0; i < n; ++i) {
            if (page[i] != (job.erase ? 0xffU : OSPI2_Manage_Object.Tx_Buffer[i])) return fail();
        }
        job.remaining -= n;
        job.address += n;
        if (job.remaining) return W25Q64_BUSY;
    }
    job.phase = DONE;
    return W25Q64_DONE;
}

const uint8_t *w25q64_map(void)
{
    uint8_t status;
    OSPI_MemoryMappedTypeDef cfg = { .TimeOutActivation = HAL_OSPI_TIMEOUT_COUNTER_DISABLE };
    if (!initialized || mapped || running() || !receive(CMD_STATUS, 0, &status, 1) ||
        (status & (STATUS_BUSY | STATUS_WRITE_ENABLE)) || !command(CMD_READ, 0, 1)) return NULL;
    if (HAL_OSPI_MemoryMapped(&hospi2, &cfg) != HAL_OK) {
        (void)HAL_OSPI_Abort(&hospi2);
        return NULL;
    }
    mapped = true;
    return (const uint8_t *)OCTOSPI2_BASE;
}

bool w25q64_unmap(void)
{
    if (!mapped || HAL_OSPI_Abort(&hospi2) != HAL_OK) return false;
    mapped = false;
    return true;
}

bool w25q64_program(uint32_t address, const uint8_t *data, size_t length)
{
    uint8_t page[W25Q64_PAGE_SIZE];
    if (data == NULL || !valid_range(address, length)) {
        return false;
    }
    while (length > 0U) {
        /* 跨页发送一条写指令会使页内地址回卷，首块必须截到当前页末。 */
        const uint32_t available = W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE);
        const uint32_t chunk = length > available ? available : (uint32_t)length;
        if (!w25q64_read(address, page, chunk)) {
            return false;
        }
        for (uint32_t i = 0; i < chunk; ++i) {
            if ((page[i] & data[i]) != data[i]) {
                return false;  /* 需要擦除，保留本页原有内容。 */
            }
        }
        /* HAL 发送缓冲区为可写指针，使用本地副本保留对外 const 接口。 */
        memcpy(page, data, chunk);
        if (!write_enable() || !command(CMD_PROGRAM, address, chunk) ||
            HAL_OSPI_Transmit(&hospi2, page, IO_TIMEOUT_MS) != HAL_OK ||
            !wait_ready(PROGRAM_TIMEOUT_MS) || !receive(CMD_READ, address, page, chunk) ||
            memcmp(page, data, chunk) != 0) {
            return false;
        }
        address += chunk;
        data += chunk;
        length -= chunk;
    }
    return true;
}

bool w25q64_erase_sector(uint32_t address)
{
    if (address % W25Q64_SECTOR_SIZE != 0U || !valid_range(address, W25Q64_SECTOR_SIZE) ||
        !write_enable() || !command(CMD_ERASE_SECTOR, address, 0) ||
        !wait_ready(ERASE_TIMEOUT_MS)) {
        return false;
    }
    /* 被写保护的扇区可能忽略指令，不能仅凭 BUSY 清零认定擦除成功。 */
    uint8_t page[W25Q64_PAGE_SIZE];
    for (uint32_t offset = 0; offset < W25Q64_SECTOR_SIZE; offset += sizeof page) {
        if (!receive(CMD_READ, address + offset, page, sizeof page)) {
            return false;
        }
        for (size_t i = 0; i < sizeof page; ++i) {
            if (page[i] != 0xFFU) {
                return false;
            }
        }
    }
    return true;
}
