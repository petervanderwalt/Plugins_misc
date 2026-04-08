/*
  sr595.c - driver code for 74HCT595 SPI shift register (output only)

  Part of grblHAL

  Copyright (c) 2026 Ooznest Ltd.

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "driver.h"

#ifdef SR595_ENABLE

#include "grbl/plugins.h"
#include "grbl/ioports.h"
#include <string.h>

#ifndef max
#define max(a,b) (((a) > (b)) ? (a) : (b))
#endif

// Number of daisy-chained 595 registers (default 1 = 8 bits)
#ifndef SR595_N_REGISTERS
#define SR595_N_REGISTERS 1
#endif

#define SR595_N_PINS (SR595_N_REGISTERS * 8)

static uint8_t sr595_out[SR595_N_REGISTERS] = {0};
static io_ports_data_t digital;
static xbar_t aux_out[SR595_N_PINS] = {0};
static enumerate_pins_ptr on_enumerate_pins;

static void sr595_update_output (void)
{
    // The driver should implement spi_write.
    // Standard practice for shift registers is MSB first.
    spi_write(sr595_out, SR595_N_REGISTERS);
}

static void digital_out_ll (xbar_t *output, float value)
{
    uint8_t reg_idx = output->pin / 8;
    uint8_t bit_idx = output->pin % 8;
    static uint8_t last_out[SR595_N_REGISTERS] = {0};

    bool on = value != 0.0f;
    if(aux_out[output->id].mode.inverted)
        on = !on;

    if(on)
        sr595_out[reg_idx] |= (1 << bit_idx);
    else
        sr595_out[reg_idx] &= ~(1 << bit_idx);

    if(memcmp(last_out, sr595_out, SR595_N_REGISTERS) != 0) {
        memcpy(last_out, sr595_out, SR595_N_REGISTERS);
        sr595_update_output();
    }
}

static bool digital_out_cfg (xbar_t *output, gpio_out_config_t *config, bool persistent)
{
    if(output->id < digital.out.n_ports) {
        if(config->inverted != aux_out[output->id].mode.inverted) {
            aux_out[output->id].mode.inverted = config->inverted;
            digital_out_ll(&aux_out[output->id], (float)((sr595_out[output->pin / 8] & (1 << (output->pin % 8))) != 0));
        }
        if(persistent)
            ioport_save_output_settings(output, config);
    }
    return output->id < digital.out.n_ports;
}

static void digital_out (uint8_t port, bool on)
{
    if(port < digital.out.n_ports)
        digital_out_ll(&aux_out[port], (on ? 1.0f : 0.0f));
}

static float digital_out_state (xbar_t *output)
{
    return (float)((sr595_out[output->pin / 8] & (1 << (output->pin % 8))) != 0);
}

static bool set_pin_function (xbar_t *output, pin_function_t function)
{
    if(output->id < digital.out.n_ports)
        aux_out[output->id].function = function;
    return output->id < digital.out.n_ports;
}

static xbar_t *get_pin_info (io_port_direction_t dir, uint8_t port)
{
    static xbar_t pin;
    if(dir == Port_Output && port < digital.out.n_ports) {
        memcpy(&pin, &aux_out[port], sizeof(xbar_t));
        pin.ports_id = &digital;
        pin.get_value = digital_out_state;
        pin.set_value = digital_out_ll;
        pin.set_function = set_pin_function;
        pin.config = digital_out_cfg;
        return &pin;
    }
    return NULL;
}

static void set_pin_description (io_port_direction_t dir, uint8_t port, const char *description)
{
    if(dir == Port_Output && port < digital.out.n_ports)
        aux_out[port].description = description;
}

static void onEnumeratePins (bool low_level, pin_info_ptr pin_info, void *data)
{
    static xbar_t pin = {};
    on_enumerate_pins(low_level, pin_info, data);
    if(!low_level) {
        for(uint_fast8_t idx = 0; idx < digital.out.n_ports; idx++) {
            memcpy(&pin, &aux_out[idx], sizeof(xbar_t));
            pin.port = "SR.";
            pin_info(&pin, data);
        }
    }
}

static void get_aux_max (xbar_t *pin, void *fn)
{
    if(pin->group == PinGroup_AuxOutput)
        *(pin_function_t *)fn = max(*(pin_function_t *)fn, pin->function + 1);
}

void sr595_init (void)
{
    io_digital_t dports = {
        .ports = &digital,
        .digital_out = digital_out,
        .get_pin_info = get_pin_info,
        .set_pin_description = set_pin_description,
    };

    pin_function_t aux_out_base = Output_Aux0;
    hal.enumerate_pins(false, get_aux_max, &aux_out_base);

    digital.out.n_ports = SR595_N_PINS;

    for(uint_fast8_t idx = 0; idx < SR595_N_PINS; idx ++) {
        aux_out[idx].id = idx;
        aux_out[idx].pin = idx;
        aux_out[idx].port = sr595_out;
        aux_out[idx].function = aux_out_base + idx;
        aux_out[idx].group = PinGroup_AuxOutput;
        aux_out[idx].cap.output = On;
        aux_out[idx].cap.external = On;
        aux_out[idx].cap.claimable = On;
        aux_out[idx].mode.output = On;
    }

    if(ioports_add_digital(&dports)) {
        on_enumerate_pins = hal.enumerate_pins;
        hal.enumerate_pins = onEnumeratePins;
        sr595_update_output();
    }
}

#endif // SR595_ENABLE
