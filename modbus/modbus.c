#include <string.h>
#include "mb_data_config.h"
#include "mb_assert.h"

#include "modbus.h"
#include "usart.h"
/*
   This example application sets up an RTU server and handles modbus requests

   While the nanoModbus stack is compatible with all function codes, this server 
   implementation specifically supports the following function codes:
   
   FC 01 (0x01) Read Coils
   FC 02 (0x02) Read Discrete Inputs
   FC 03 (0x03) Read Holding Registers
   FC 04 (0x04) Read Input Registers
   FC 05 (0x05) Write Single Coil
   FC 06 (0x06) Write Single Register
   FC 15 (0x0F) Write Multiple Coils
   FC 16 (0x10) Write Multiple Registers
*/

static nmbs_platform_conf platform_conf;
static nmbs_callbacks callbacks;
static nmbs_t nmbs;

static volatile circular_buffer modbus_usart_rx_cb;
uint8_t  rx_byte;

/* private variable ===========================================*/

// A single nmbs_bitfield variable can keep 2000 coils
nmbs_bitfield server_coils = {0};
uint16_t server_registers[REGS_ADDR_MAX + 1];
// Read-only data: discrete inputs and input registers
nmbs_bitfield server_discrete_inputs = {0};
uint16_t server_input_registers[INPUT_REGS_ADDR_MAX + 1];



void _reg_set(uint16_t *reg, uint16_t addr, uint16_t value) 
{
	reg[addr] = value;
}

uint16_t _reg_get(uint16_t *reg, uint16_t addr) 
{
	return reg[addr];
}

uint8_t _get_bit(uint8_t *bit, uint16_t addr)
{
	
	uint8_t byte_index = addr / 8;
	uint8_t bit_index  = addr % 8;

	return (uint8_t)((bit[byte_index] >> bit_index) & 0x01);
}

void _set_bit(uint8_t *bit, uint16_t addr, uint8_t status)
{

	uint8_t byte_index = addr / 8;
	uint8_t bit_index  = addr % 8;

	uint8_t val = 1 << bit_index;
	if (status)
		bit[byte_index] = (uint8_t)(bit[byte_index] | val);
	else
		bit[byte_index] = (uint8_t)(bit[byte_index] & (~val));
}



void mb_coil_set(uint16_t addr, uint8_t status) 
{
	_set_bit(server_coils, addr, status);
}

uint8_t mb_coil_get(uint16_t addr) 
{
	return _get_bit(server_coils, addr);
}

void mb_discrete_input_set(uint16_t addr, uint8_t status) 
{
	_set_bit(server_discrete_inputs, addr, status);
}

uint8_t mb_discrete_input_get(uint16_t addr) 
{
	return _get_bit(server_discrete_inputs, addr);
}

void mb_input_reg_set(uint16_t addr, uint16_t value) 
{
	_reg_set(server_input_registers, addr, value);
}

uint16_t mb_input_reg_get(uint16_t addr) 
{
	return _reg_get(server_input_registers, addr);
}

void mb_holding_reg_set(uint16_t addr, uint16_t value) 
{
	_reg_set(server_registers, addr, value);
}

uint16_t mb_holding_reg_get(uint16_t addr) 
{
	return _reg_get(server_registers, addr);
}

void Modbus_test(void)
{
	uint8_t i;
	// Test Data
	//for(i=0;i<16;i++)
	//{
	  
	  //mb_holding_reg_set(i,i*1);
	  //mb_input_reg_set(i,i*1);
	  //mb_coil_set(5, 1);
	  //mb_discrete_input_set(i, 1);
	//}
	printf("\r\n");
	//HAL_Delay(100);

	for(i=0;i<16;i++)
	{
	  
	  //_holding_reg_get(i);

	  //printf("mb_holding_reg_get(%02d) = %d\r\n",i,mb_holding_reg_get(i));
	  printf("mb_coil_get(%02d) = %d\r\n",i,mb_coil_get(i));
	}
	printf("mb_coil_get(2000) = %d\r\n",mb_coil_get(2000));
	HAL_Delay(500);

}


//---------------------------------------------------------------------------

int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg);
//---------------------------------------------------------------------------

void onError(void) 
{
    // Trap here
    while(1);
}


static nmbs_error handle_read_coils(uint16_t address, uint16_t quantity, nmbs_bitfield coils_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our coils values into coils_out
    for (int i = 0; i < quantity; i++) 
	{
        bool value = nmbs_bitfield_read(server_coils, address + i);
        nmbs_bitfield_write(coils_out, i, value);
    }

    return NMBS_ERROR_NONE;
}


static nmbs_error handle_write_multiple_coils(uint16_t address, uint16_t quantity, const nmbs_bitfield coils, uint8_t unit_id, void* arg) 
{
    if (address + quantity > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write coils values to our server_coils
    for (int i = 0; i < quantity; i++) 
	{
        nmbs_bitfield_write(server_coils, address + i, nmbs_bitfield_read(coils, i));
    }

    return NMBS_ERROR_NONE;
}

static nmbs_error handle_write_single_coil(uint16_t address, bool value, uint8_t unit_id, void* arg) 
{
    if (address > COILS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write coils values to our server_coils
	nmbs_bitfield_write(server_coils, address, value);

    return NMBS_ERROR_NONE;
}

static nmbs_error handle_read_discrete_inputs(uint16_t address, uint16_t quantity, nmbs_bitfield inputs_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > DISCRETE_INPUTS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our discrete input values into inputs_out
    for (int i = 0; i < quantity; i++) 
	{
        bool value = nmbs_bitfield_read(server_discrete_inputs, address + i);
        nmbs_bitfield_write(inputs_out, i, value);
    }

    return NMBS_ERROR_NONE;
}


static nmbs_error handle_read_holding_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our registers values into registers_out
    for (int i = 0; i < quantity; i++)
    {
        registers_out[i] = server_registers[address + i];
    }
	
    return NMBS_ERROR_NONE;
}


static nmbs_error handle_read_input_registers(uint16_t address, uint16_t quantity, uint16_t* registers_out, uint8_t unit_id, void* arg) 
{
    if (address + quantity > INPUT_REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Read our input registers values into registers_out
    for (int i = 0; i < quantity; i++)
    {
        registers_out[i] = server_input_registers[address + i];
    }

    return NMBS_ERROR_NONE;
}


static nmbs_error handle_write_multiple_registers(uint16_t address, uint16_t quantity, const uint16_t* registers, uint8_t unit_id, void* arg) 
{
    if (address + quantity > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write registers values to our server_registers
    for (int i = 0; i < quantity; i++)
    {
        server_registers[address + i] = registers[i];
    }

    return NMBS_ERROR_NONE;
}

static nmbs_error handle_write_single_register(uint16_t address, uint16_t value, uint8_t unit_id, void* arg)
{
    
    if (address > REGS_ADDR_MAX + 1)
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;

    // Write registers values to our server_registers
    server_registers[address] = value;

    return NMBS_ERROR_NONE;   
}

//---------------------------------------------------------------------------

void Modbus_Init(void)
{
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
	cb_init(&modbus_usart_rx_cb);

    nmbs_platform_conf_create(&platform_conf);
    platform_conf.transport = NMBS_TRANSPORT_RTU;
    platform_conf.read      = read_serial;
    platform_conf.write     = write_serial;
    platform_conf.arg       = NULL;

    nmbs_callbacks_create(&callbacks);
    callbacks.read_coils               = handle_read_coils;
    callbacks.read_discrete_inputs     = handle_read_discrete_inputs;
    callbacks.write_multiple_coils     = handle_write_multiple_coils;
    callbacks.write_single_coil        = handle_write_single_coil;
    callbacks.read_holding_registers   = handle_read_holding_registers;
    callbacks.read_input_registers     = handle_read_input_registers;
    callbacks.write_multiple_registers = handle_write_multiple_registers;
    callbacks.write_single_register    = handle_write_single_register;
	
    // Create the modbus server
    nmbs_error err = nmbs_server_create(&nmbs, RTU_SERVER_ADDRESS, &platform_conf, &callbacks);
    if (err != NMBS_ERROR_NONE) 
	{
        onError();
    }

    nmbs_set_read_timeout(&nmbs, 10);
    nmbs_set_byte_timeout(&nmbs, 5);
}

void Modbus_Process(void) 
{
    nmbs_error err;

    err = nmbs_server_poll(&nmbs);
    // This will probably never happen, since we don't return < 0 in our platform funcs
    if (err == NMBS_ERROR_TRANSPORT)
	{
        onError();
    } 

	Modbus_test();
}



/*========================================================================*/

 
//*****************************************************************************
int32_t read_serial(uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
    const uint32_t start_tick = HAL_GetTick();
    uint16_t  i = 0;
    while (i < count)
    {
        if (!cb_is_empty(&modbus_usart_rx_cb))
        {
            // Ensure atomic access to modbus_usart_rx_cb
            __disable_irq();
            buf[i] = cb_consume(&modbus_usart_rx_cb);
            __enable_irq();
            i++;
        }
        else
        {
            // Abort in case of timeout
            const uint32_t this_tick = HAL_GetTick();
            const int32_t elapsed_ms = this_tick - start_tick;
            if (elapsed_ms > byte_timeout_ms && byte_timeout_ms >= 0)
            {
                break;
            }
        }
    };
    return i == count ? count : 0;

    
}

//---------------------------------------------------------------------------

// UART-based write function
//
// Parameters:
//   buf             - pointer to the buffer containing data to send
//   count           - number of bytes to write
//   byte_timeout_ms - timeout in milliseconds to wait to send each byte:
//                       if > 0, wait that many ms per byte;
//                       if 0, one non-blocking attempt;
//                       if < 0, wait indefinitely.
//   arg             - a pointer to the UART handle (or can be unused if you hardwire UART1)
// Returns:
//   The number of bytes actually written. A value less than "count" indicates that a
//   per?byte timeout occurred. A negative return value indicates a transport error.

int32_t write_serial(const uint8_t* buf, uint16_t count, int32_t byte_timeout_ms, void* arg)
{
	(void)arg; 
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, (uint8_t*)buf, count, byte_timeout_ms > 0 ? byte_timeout_ms * count : HAL_MAX_DELAY);
	//rx_tail = rx_head; /* throw away echo if RE doesn't turn off during transmission */
    return (status == HAL_OK) ? (int32_t)count : 0;
}


/* UART RX interrupt callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) 
{
    if (huart->Instance == USART1) 
    {
		cb_produce(&modbus_usart_rx_cb, rx_byte);
	    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);  // re-arm
    }
}
