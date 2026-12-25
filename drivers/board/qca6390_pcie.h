#ifndef _BOARD_QCA6390_PCIE_H_
#define _BOARD_QCA6390_PCIE_H_

#include <stdbool.h>
#include <stdint.h>

bool qca6390_pcie_board(void);
bool qca6390_pcie_power(bool on);
uint32_t qca6390_pcie_config_read(uint32_t offset, unsigned width);
void qca6390_pcie_config_write(uint32_t offset, uint32_t value, unsigned width);
bool qca6390_pcie_bar(unsigned bar, uint64_t *physical, uint64_t *size);
void qca6390_pcie_quiesce(void);

#endif
