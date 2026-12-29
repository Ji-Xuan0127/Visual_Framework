#include "bsp_w25q64.h"

#include "octospi.h"
#include <string.h>

/* W25Q64JV 标准 SPI 指令，避免修改非易失 QE 位。0x03 普通读取使用 30 MHz。 */
enum {
    CMD_READ_ID = 0x9F,
    CMD_STATUS = 0x05,
    CMD_READ = 0x03,
    CMD_WRITE_ENABLE = 0x06,
    CMD_PROGRAM = 0x02,
    CMD_ERASE_SECTOR = 0x20,
    STATUS_BUSY = 1U,
    STATUS_WRITE_ENABLE = 2U,
    IO_TIMEOUT_MS = 10U,
    PROGRAM_TIMEOUT_MS = 10U,
    ERASE_TIMEOUT_MS = 500U
};

static bool initialized;

static bool command(uint8_t opcode, uint32_t address, uint32_t length)
{
    const bool addressed = opcode == CMD_READ || opcode == CMD_PROGRAM ||
                           opcode == CMD_ERASE_SECTOR;
    OSPI_RegularCmdTypeDef cmd = {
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
    return initialized && length != 0U && address < W25Q64_CAPACITY &&
           length <= W25Q64_CAPACITY - address;
}

bool w25q64_init(void)
{
    uint8_t id[3];
    initialized = wait_ready(ERASE_TIMEOUT_MS) &&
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
