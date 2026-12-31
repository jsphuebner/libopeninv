/*
 * This file is part of the libopeninv project.
 *
 * Copyright (C) 2011 Johannes Huebner <dev@johanneshuebner.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <libopencm3/stm32/flash.h>
#include <libopencm3/stm32/desig.h>
#include <libopencm3/stm32/crc.h>
#include "params.h"
#include "param_save.h"
#include "hwdefs.h"
#include "my_string.h"

#define NUM_PARAMS ((PARAM_BLKSIZE - 8) / sizeof(PARAM_ENTRY))
#define PARAM_WORDS (PARAM_BLKSIZE / 4)

typedef struct
{
   uint16_t key;
   uint8_t dummy;
   uint8_t flags;
   uint32_t value;
} PARAM_ENTRY;

typedef struct
{
   PARAM_ENTRY data[NUM_PARAMS];
   uint32_t crc;
   uint32_t padding;
} PARAM_PAGE;

static uint32_t GetFlashAddress()
{
   uint32_t flashSize = desig_get_flash_size();

   //Always save parameters to last flash page
   return FLASH_BASE + flashSize * 1024 - PARAM_BLKNUM * PARAM_BLKSIZE;
}

static uint32_t parm_page_word(uint32_t idx)
{
   uint32_t param = idx >> 1;

   if (param < NUM_PARAMS && param < Param::PARAM_LAST)
   {
      if (Param::GetType((Param::PARAM_NUM)param) == Param::TYPE_PARAM)
      {
         const Param::Attributes *pAtr = Param::GetAttrib((Param::PARAM_NUM)param);
         uint32_t flags = (uint32_t)Param::GetFlag((Param::PARAM_NUM)param);
         uint32_t key = pAtr->id;

         if (idx & 1)
            return (uint32_t)Param::Get((Param::PARAM_NUM)param);
         else
            return (key & 0xFFFF) | (0xFF << 16) | ((flags & 0xFF) << 24);
      }
   }

   return 0xFFFFFFFF;
}

/**
* Save parameters to flash
*
* @return CRC of parameter flash page
*/
uint32_t parm_save()
{
   uint32_t idx;
   uint32_t paramAddress = GetFlashAddress();
   uint32_t check = 0xFFFFFFFF;
   uint32_t* baseAddress = (uint32_t*)paramAddress;
   uint32_t crc = 0;

   for (int i = 0; i < PARAM_WORDS; i++, baseAddress++)
      check &= *baseAddress;

   crc_reset();
   flash_unlock();

   if (check != 0xFFFFFFFF)
      flash_erase_page(paramAddress);

   for (idx = 0; idx < PARAM_WORDS; idx++)
   {
      uint32_t data = parm_page_word(idx);

      if (idx < (2 * NUM_PARAMS))
         crc = crc_calculate(data);
      else if (idx == (2 * NUM_PARAMS))
         data = crc;

      flash_program_word(paramAddress + idx * sizeof(uint32_t), data);
   }
   flash_lock();
   return crc;
}

/**
* Load parameters from flash
*
* @retval 0 Parameters loaded successfully
* @retval -1 CRC error, parameters not loaded
*/
int parm_load()
{
   uint32_t paramAddress = GetFlashAddress();
   PARAM_PAGE *parmPage = (PARAM_PAGE *)paramAddress;

   crc_reset();
   uint32_t crc = crc_calculate_block(((uint32_t*)parmPage), (2 * NUM_PARAMS));

   if (crc == parmPage->crc)
   {
      for (unsigned int idxPage = 0; idxPage < NUM_PARAMS; idxPage++)
      {
         Param::PARAM_NUM idx = Param::NumFromId(parmPage->data[idxPage].key);
         if (idx != Param::PARAM_INVALID && Param::GetType((Param::PARAM_NUM)idx) == Param::TYPE_PARAM)
         {
            Param::SetFixed(idx, parmPage->data[idxPage].value);
            Param::SetFlagsRaw(idx, parmPage->data[idxPage].flags);
         }
      }
      return 0;
   }

   return -1;
}
