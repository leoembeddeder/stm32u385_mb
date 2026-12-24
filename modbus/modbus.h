#ifndef MODBUS_H
#define	MODBUS_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_ring.h"
#include "nanomodbus.h"




// Define number of coils and registers for the server
#define COILS_ADDR_MAX MB_COIL_NUM
#define REGS_ADDR_MAX  MB_REG_HOLDING_NUM

// Define number of discrete inputs and input registers for the server
#define DISCRETE_INPUTS_ADDR_MAX MB_COIL_NUM
#define INPUT_REGS_ADDR_MAX      MB_REG_INPUT_NUM

// Our RTU address
#define RTU_SERVER_ADDRESS 1


extern nmbs_bitfield server_coils;
extern uint16_t server_registers[];
// Expose server data arrays for external population
extern nmbs_bitfield server_discrete_inputs;
extern uint16_t server_input_registers[];
    
void Modbus_Init(void);
void Modbus_Process(void);
void Modbus_test(void);

void _reg_set(uint16_t *reg, uint16_t addr, uint16_t value);
uint16_t _reg_get(uint16_t *reg, uint16_t addr);
uint8_t _get_bit(uint8_t *bit, uint16_t addr);
void _set_bit(uint8_t *bit, uint16_t addr, uint8_t status);
void mb_coil_set(uint16_t addr, uint8_t status);
uint8_t mb_coil_get(uint16_t addr);
void mb_discrete_input_set(uint16_t addr, uint8_t status);
uint8_t mb_discrete_input_get(uint16_t addr);
void mb_input_reg_set(uint16_t addr, uint16_t value);
uint16_t mb_input_reg_get(uint16_t addr);
void mb_holding_reg_set(uint16_t addr, uint16_t value);
uint16_t mb_holding_reg_get(uint16_t addr);


#endif	/* MODBUS_H */

