#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <errno.h>
#include <string.h>
#include <hw/inout.h>

#define MONITOR_PIN 12
#define TACH_PIN    16
#define FAN_CTRL_PIN 25  // Change this to your fan control pin

// Pi 5 RP1 GPIO base address
#define RP1_GPIO_BASE       0x1f000d0000ULL
#define RP1_GPIO_SIZE       0x30000

// RP1 has separate IO banks
#define RP1_IO_BANK0_OFFSET     0x00000
#define RP1_PADS_BANK0_OFFSET   0x00020000

// Per-pin registers in IO bank (each pin has 8 bytes)
#define RP1_GPIO_STATUS(pin)    (RP1_IO_BANK0_OFFSET + (pin) * 8)
#define RP1_GPIO_CTRL(pin)      (RP1_IO_BANK0_OFFSET + (pin) * 8 + 4)

// Pad control - each pin has 4 bytes
#define RP1_PAD_CTRL(pin)       (RP1_PADS_BANK0_OFFSET + 4 + (pin) * 4)

// RIO (register I/O) for setting/clearing outputs
#define RP1_RIO_OFFSET          0x10000
#define RP1_RIO_OUT             (RP1_RIO_OFFSET + 0x00)
#define RP1_RIO_OE              (RP1_RIO_OFFSET + 0x04)
#define RP1_RIO_SET             (RP1_RIO_OFFSET + 0x2000)
#define RP1_RIO_CLR             (RP1_RIO_OFFSET + 0x3000)

// GPIO CTRL register values
#define RP1_GPIO_CTRL_FUNCSEL_MASK  0x1f
#define RP1_GPIO_CTRL_FUNCSEL_NULL  0x1f
#define RP1_GPIO_CTRL_FUNCSEL_GPIO  0x05

// Pad control bits for RP1
#define RP1_PAD_SLEWFAST    (1 << 0)
#define RP1_PAD_SCHMITT     (1 << 1)
#define RP1_PAD_PDE         (1 << 2)
#define RP1_PAD_PUE         (1 << 3)
#define RP1_PAD_DRIVE_2MA   (0 << 4)
#define RP1_PAD_DRIVE_4MA   (1 << 4)
#define RP1_PAD_DRIVE_8MA   (2 << 4)
#define RP1_PAD_DRIVE_12MA  (3 << 4)
#define RP1_PAD_IE          (1 << 6)
#define RP1_PAD_OD          (1 << 7)

// GPIO STATUS register bits
#define RP1_GPIO_STATUS_LEVEL_BIT   17

volatile uint32_t *gpio_base = NULL;

int rp1_gpio_map(void) {
    printf("Trying mmap_device_memory at 0x%llx...\n", (unsigned long long)RP1_GPIO_BASE);
    
    gpio_base = mmap_device_memory(NULL, RP1_GPIO_SIZE,
                                   PROT_READ | PROT_WRITE | PROT_NOCACHE,
                                   0, RP1_GPIO_BASE);
    
    if (gpio_base == MAP_FAILED) {
        printf("mmap_device_memory failed: %s (errno=%d)\n", strerror(errno), errno);
        return 0;
    }
    
    printf("GPIO mapped successfully at %p\n", (void*)gpio_base);
    return 1;
}

void rp1_gpio_unmap(void) {
    if (gpio_base && gpio_base != MAP_FAILED) {
        munmap_device_memory((void*)gpio_base, RP1_GPIO_SIZE);
    }
}

void rp1_gpio_set_input_pullup(uint32_t pin) {
    volatile uint32_t *ctrl = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_GPIO_CTRL(pin));
    volatile uint32_t *pad = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_PAD_CTRL(pin));
    
    printf("Pin %u (input): CTRL=0x%08x, PAD=0x%08x\n", pin, *ctrl, *pad);
    
    *pad = RP1_PAD_IE | RP1_PAD_PUE | RP1_PAD_SCHMITT | RP1_PAD_OD;
    *ctrl = RP1_GPIO_CTRL_FUNCSEL_GPIO;
    
    printf("Pin %u after: CTRL=0x%08x, PAD=0x%08x\n", pin, *ctrl, *pad);
}

void rp1_gpio_set_output(uint32_t pin) {
    volatile uint32_t *ctrl = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_GPIO_CTRL(pin));
    volatile uint32_t *pad = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_PAD_CTRL(pin));
    volatile uint32_t *oe = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_RIO_OE);
    
    printf("Pin %u (output): CTRL=0x%08x, PAD=0x%08x\n", pin, *ctrl, *pad);
    
    // Set pad for output: drive strength, no pull, output enabled
    *pad = RP1_PAD_DRIVE_8MA | RP1_PAD_SLEWFAST;
    *ctrl = RP1_GPIO_CTRL_FUNCSEL_GPIO;
    
    // Enable output
    *oe |= (1 << pin);
    
    printf("Pin %u after: CTRL=0x%08x, PAD=0x%08x, OE=0x%08x\n", pin, *ctrl, *pad, *oe);
}

void rp1_gpio_write(uint32_t pin, uint32_t value) {
    if (value) {
        volatile uint32_t *set = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_RIO_SET);
        *set = (1 << pin);
    } else {
        volatile uint32_t *clr = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_RIO_CLR);
        *clr = (1 << pin);
    }
}

uint32_t rp1_gpio_read(uint32_t pin) {
    volatile uint32_t *status = (volatile uint32_t*)((uint8_t*)gpio_base + RP1_GPIO_STATUS(pin));
    uint32_t val = *status;
    return (val >> RP1_GPIO_STATUS_LEVEL_BIT) & 1;
}

volatile int pulse_count = 0;
volatile int keep_running = 1;
volatile double stop_time = 0.0;

int main() {
    uint32_t last_monitor_state = 1;
    uint32_t last_tach_state = 0;
    struct timespec start_time, current_time;

    printf("SafetySwitch for Raspberry Pi 5 / QNX\n");
    printf("======================================\n");

    if (ThreadCtl(_NTO_TCTL_IO, 0) == -1) {
        printf("ThreadCtl failed: %s (errno=%d)\n", strerror(errno), errno);
        return 1;
    }
    printf("I/O privileges granted\n");

    if (!rp1_gpio_map()) {
        printf("\nFailed to map GPIO registers.\n");
        return 1;
    }

    printf("Configuring GPIO pins...\n");
    rp1_gpio_set_input_pullup(MONITOR_PIN);
    rp1_gpio_set_input_pullup(TACH_PIN);
    rp1_gpio_set_output(FAN_CTRL_PIN);

    // Turn fan ON
    rp1_gpio_write(FAN_CTRL_PIN, 1);
    printf("Fan turned ON (Pin %d = HIGH)\n", FAN_CTRL_PIN);

    usleep(100000);

    last_monitor_state = rp1_gpio_read(MONITOR_PIN);
    last_tach_state = rp1_gpio_read(TACH_PIN);

    printf("Pi 5 Fan Monitor Active. Ground Pin %d for Emergency Stop.\n", MONITOR_PIN);
    printf("Initial state - Monitor: %u, Tach: %u\n", last_monitor_state, last_tach_state);

    if (last_monitor_state == 0) {
        printf("WARNING: Monitor pin is LOW. Waiting for it to go HIGH first...\n");
        while (rp1_gpio_read(MONITOR_PIN) == 0 && keep_running) {
            usleep(10000);
        }
        last_monitor_state = 1;
        printf("Monitor pin is now HIGH. Monitoring started.\n");
    }

    clock_gettime(CLOCK_MONOTONIC, &start_time);

    while (keep_running) {
        uint32_t monitor_val = rp1_gpio_read(MONITOR_PIN);
        if (monitor_val == 0 && last_monitor_state == 1) {
            clock_gettime(CLOCK_MONOTONIC, &current_time);
            stop_time = current_time.tv_sec + current_time.tv_nsec / 1e9;
            
            // STOP THE FAN IMMEDIATELY
            rp1_gpio_write(FAN_CTRL_PIN, 0);
            
            printf("\n[STOP] Emergency Stop Triggered! Fan OFF.\n");
            keep_running = 0;
            break;
        }
        last_monitor_state = monitor_val;

        uint32_t tach_val = rp1_gpio_read(TACH_PIN);
        if (tach_val == 1 && last_tach_state == 0) {
            pulse_count++;
        }
        last_tach_state = tach_val;

        clock_gettime(CLOCK_MONOTONIC, &current_time);
        if (current_time.tv_sec > start_time.tv_sec) {
            int rpm = (pulse_count / 2) * 60;
            printf("\rFan Speed: %d RPM    ", rpm);
            fflush(stdout);
            pulse_count = 0;
            start_time = current_time;
        }

        usleep(100);
    }

    struct timespec end_time;
    clock_gettime(CLOCK_MONOTONIC, &end_time);
    double end = end_time.tv_sec + end_time.tv_nsec / 1e9;
    printf("Response time: %f seconds\n", end - stop_time);

    rp1_gpio_unmap();
    printf("Shutdown complete.\n");
    
    return 0;
}