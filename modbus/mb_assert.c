#include "mb_assert.h"
#include "main.h"

void __mb_failure(void)
{
	__disable_irq();
	while(1);
}
