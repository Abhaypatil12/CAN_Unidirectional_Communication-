#include "driverlib.h"
#include "device.h"

//------------------------------------------------------------------
// CAN RECEIVER - CAN-A on GPIO19 (TX) / GPIO18 (RX), 500 kbit/s
// Receives frame ID 0x100.
// LED_RX    : short blink for every frame received
// LED_ERROR : on if a frame was missed or the data pattern was wrong
//------------------------------------------------------------------
#define LED_RX      3U      // green
#define LED_ERROR   2U      // red
#define LED_ON      0U      // swap if your LEDs are active-high
#define LED_OFF     1U

#define MSG_ID      0x100U
#define RX_OBJ      1U

// ---- Watch these ----
uint32_t rxCount    = 0;    // frames received
uint32_t rxCounter  = 0;    // counter value from the last frame
uint32_t rxMissed   = 0;    // gaps in the counter
uint32_t dataErrors = 0;    // frames with a wrong check pattern
uint32_t canStatus  = 0;    // CAN_ES register (bits 2:0 = LEC)
uint32_t tec = 0, rec = 0;
uint16_t rxData[8];         // last frame received
uint32_t frameCount = 0;    // +1 for every frame received (compare with the transmitter)

static void initLed(uint32_t pin)
{
    GPIO_setPadConfig(pin, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(pin, GPIO_DIR_MODE_OUT);
    GPIO_writePin(pin, LED_OFF);
}

void main(void)
{
    uint32_t value;

    Device_init();
    Device_initGPIO();

    initLed(LED_RX);
    initLed(LED_ERROR);

    // CAN-A pins
    GPIO_setPinConfig(GPIO_18_CANA_RX);
    GPIO_setPinConfig(GPIO_19_CANA_TX);   // needed: the receiver sends the ACK bit

    // Give CAN-A to the C28x (not the CM core)
    SysCtl_allocateSharedPeripheral(SYSCTL_PALLOCATE_CAN_A, 0x0U);

    CAN_initModule(CANA_BASE);
    CAN_setBitRate(CANA_BASE, DEVICE_SYSCLK_FREQ, 500000, 20);
    CAN_setupMessageObject(CANA_BASE, RX_OBJ, MSG_ID, CAN_MSG_FRAME_STD,
                           CAN_MSG_OBJ_TYPE_RX, 0x7FF, CAN_MSG_OBJ_USE_ID_FILTER, 8);
    // Rejoin the bus automatically ~100 ms after a bus-off (e.g. ISO1042 powered later)
    CAN_enableAutoBusOn(CANA_BASE);
    CAN_setAutoBusOnTime(CANA_BASE, DEVICE_SYSCLK_FREQ / 10UL);

    CAN_startModule(CANA_BASE);

    for (;;)
    {
        if (CAN_readMessage(CANA_BASE, RX_OBJ, rxData))
        {
            value = ((uint32_t)rxData[0] << 24) | ((uint32_t)rxData[1] << 16) |
                    ((uint32_t)rxData[2] << 8)  |  (uint32_t)rxData[3];

            // Counter should go up by exactly 1
            if (rxCount > 0U && value != rxCounter + 1U)
            {
                rxMissed++;
            }

            // Check pattern in bytes 4-7
            if (rxData[4] != 0xA5 || rxData[5] != 0x5A ||
                rxData[6] != 0x12 || rxData[7] != 0x34)
            {
                dataErrors++;
            }

            rxCounter = value;
            rxCount++;
            frameCount++;

            if (rxMissed > 0U || dataErrors > 0U)
                GPIO_writePin(LED_ERROR, LED_ON);

            GPIO_writePin(LED_RX, LED_ON);      // blink = frame received
            DEVICE_DELAY_US(100000);
            GPIO_writePin(LED_RX, LED_OFF);
        }

        canStatus = CAN_getStatus(CANA_BASE);
        CAN_getErrorCount(CANA_BASE, &rec, &tec);   // driverlib order: (base, rxCount, txCount)

        DEVICE_DELAY_US(1000);                  // check every 1 ms
    }
}
