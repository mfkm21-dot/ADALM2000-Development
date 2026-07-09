#include <stdlib.h>
#include <stdio.h>
#include "iio.h"
#include <signal.h>
#include <windows.h>
#include <math.h>
#include "calibration.h"

#define PI 3.14159

int CreateContext(struct iio_context** ctx) {
    int i;

    printf("Scanning for IIO devices...\n");

    // Create a scan context object used to find devices
    struct iio_scan_context* scan_ctx = iio_create_scan_context("usb", 0);  // expecting a usb device
    if (!scan_ctx) {  //error handling if couldn't create a context
        printf("Failed to create scan context\n");
        return 1;
    }

    // Find all USB devices
    struct iio_context_info** info;
    size_t count = iio_scan_context_get_info_list(scan_ctx, &info); //number of contexts (collection of IIO devices) found
    if (count < 0) { //error handling if failed to get context info
        printf("Scan failed\n");
        iio_scan_context_destroy(scan_ctx);
        return 1;
    }

    //prints the devices found and the description and uri for each device
    printf("Found %zd device(s):\n", count);
    for (i = 0; i < count; i++) {
        printf("  [%d] %s -- %s\n", i,
            iio_context_info_get_description(info[i]),
            iio_context_info_get_uri(info[i]));
    }

    //error handling if number of devices found = 0
    if (count == 0) {
        printf("No devices found. Check USB connection and drivers.\n");
        iio_context_info_list_free(info);
        iio_scan_context_destroy(scan_ctx);
        return 1;
    }

    // Try to connect to the first found device
    const char* uri = iio_context_info_get_uri(info[0]);
    printf("\nConnecting to: %s\n", uri);

    // creates an actual context (which contains the representation of an iio context vs a scan context which is used to find devices)
    // from the uri and destroys the previously created scan context. Not sure if this is necessary yet?
    *ctx = iio_create_context_from_uri(uri);
    iio_context_info_list_free(info);
    iio_scan_context_destroy(scan_ctx);
    if (!*ctx) { //error handling
        printf("Failed to create context\n");
        return 1;
    }

    // Print some info about what we connected to
    printf("Connected! Context info:\n");
    printf("  Description: %s\n", iio_context_get_description(*ctx));
    printf("  Devices found: %u\n", iio_context_get_devices_count(*ctx));
    printf("Backend description string: %s\n\n",
        iio_context_get_description(*ctx));

    return 0;
}

static volatile bool app_running = true;
static int exit_code = EXIT_SUCCESS;

static struct iio_context* ctx;
static unsigned int num_samples;


void handle_sigint(int sig) {
    printf("\nCaught signal %d (Ctrl+C). Exiting gracefully...\n", sig);
    app_running = false;
    //iio_buffer_cancel(buffer);
    // Perform cleanup here if necessary
    exit(0);
}

#define BUFFER_SIZE 1024

void setDAC(struct iio_context* ctx)
{
    bool cyclic_buffer = true;
    int ret;

    struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
    struct iio_channel* chn0 = iio_device_find_channel(dacA, "voltage0", true);

    ret = iio_device_attr_write_longlong(dacA, "sampling_frequency", 75000000);

    iio_channel_enable(chn0);
    struct iio_buffer* buffer = iio_device_create_buffer(dacA, BUFFER_SIZE, cyclic_buffer);

    int16_t ampl = 32767;
    printf("values in buffer:\n");

    int16_t* start = (int16_t*)iio_buffer_start(buffer);
    int16_t* end = (int16_t*)iio_buffer_end(buffer);

    size_t N = end - start;

    for (size_t i = 0; i < N; i++) {
        start[i] = (int16_t)(32767 * sin(2 * PI * i / N));
    }

    iio_buffer_push(buffer);


    printf("done with loop\n");

}

int initializeContext(struct iio_context *ctx)
{
    struct iio_device* ad9963 = iio_context_find_device(ctx, "ad9963");
    struct iio_device* m2k_fabric = iio_context_find_device(ctx, "m2k-fabric");
    struct iio_device* m2k_adc_trigger = iio_context_find_device(ctx, "m2k-adc-trigger");

    struct iio_device* voltage0in = iio_device_find_channel(m2k_fabric, "voltage0", false);
    struct iio_device* voltage1in = iio_device_find_channel(m2k_fabric, "voltage1", false);

    int ret;

    ret = iio_device_reg_write(ad9963, 0x68, 0x05);
    ret = iio_device_reg_write(ad9963, 0x6B, 0x05);
    ret = iio_device_reg_write(ad9963, 0x69, 0x1C);
    ret = iio_device_reg_write(ad9963, 0x6C, 0x1C);
    ret = iio_device_reg_write(ad9963, 0x6A, 0x20);
    ret = iio_device_reg_write(ad9963, 0x6D, 0x20);

    ret = iio_channel_attr_write_bool(voltage0in, "powerdown", false);
    ret = iio_channel_attr_write_bool(voltage1in, "powerdown", false);

    ret = iio_device_attr_write_bool(m2k_fabric, "clk_powerdown", false);

    ret = iio_context_set_timeout(ctx, 0);

    ret = iio_device_attr_write_bool(m2k_adc_trigger, "streaming", false);
    
    return ret;
}


int powerDown(struct iio_context* ctx)
{
    struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
    struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
    struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
    struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
    struct iio_device* ad5627 = iio_context_find_device(ctx, "ad5627");

    struct iio_channel* fabric_ch0in = iio_device_find_channel(fabric, "voltage0", false);
    struct iio_channel* fabric_ch1in = iio_device_find_channel(fabric, "voltage1", false);
    struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
    struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);
    struct iio_channel* fabric_ch2 = iio_device_find_channel(fabric, "voltage2", true);
    struct iio_channel* fabric_ch3 = iio_device_find_channel(fabric, "voltage3", true);
    struct iio_channel* ad5627_ch0 = iio_device_find_channel(fabric, "voltage0", true);
    struct iio_channel* ad5627_ch1 = iio_device_find_channel(fabric, "voltage1", true);


    int ret;

    ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", true);
    ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", true);

    ret = iio_device_attr_write_bool(dacA, "dma_sync", true);
    ret = iio_device_attr_write_bool(dacB, "dma_sync", true);

    ret = iio_channel_attr_write_bool(fabric_ch0in, "powerdown", false);
    ret = iio_channel_attr_write_bool(fabric_ch1in, "powerdown", false);

    ret = iio_device_attr_write_bool(fabric, "clk_powerdown", true);

    ret = iio_channel_attr_write_bool(fabric_ch2, "user_supply_powerdown", true);
    ret = iio_channel_attr_write_bool(fabric_ch3, "user_supply_powerdown", true);

    ret = iio_channel_attr_write_bool(ad5627_ch0, "powerdown", true);
    ret = iio_channel_attr_write_bool(ad5627_ch1, "powerdown", true);
    
    iio_context_destroy(ctx);
    return ret;
}




int main() {




    signal(SIGINT, handle_sigint);


    if (CreateContext(&ctx)) {
        printf("Create Context Failed\n");
        return -1;
    }

    int ret;

    ret = initializeContext(ctx);

    ret = adcReset(ctx);
    ret = dacReset(ctx);

    ret = calibrateADC(ctx);
    ret = calibrateDAC(ctx);

    ret = enableADCchannel(ctx, 0, true);
    ret = enableADCchannel(ctx, 1, true);

    ret = setAdcSamplerate(ctx, 100000);

    ret = setRange(ctx, 0, -10.0, 10.0);
    ret = setRange(ctx, 1, -25.0, 25.0);

    ret = setDacSamplerate(ctx, 0, 750000);
    ret = setDacSamplerate(ctx, 1, 750000);

    ret = enableDACchannel(ctx, 0, true);
    ret = enableDACchannel(ctx, 1, true);

    int16_t *dacAdata = malloc(1024 * sizeof(*dacAdata));
    int16_t *dacBdata = malloc(1024 * sizeof(*dacBdata));

    if ((dacAdata == NULL) || (dacBdata == NULL)) {
        fprintf(stderr, "Memory allocation failed\n");
        return -1;
    }


    for (int i = 0; i < 1024; i++)
    {
        double rad = 2 * PI * (i / 1024.0);
        double val = sin(rad);
        dacAdata[i] = convertVoltsToRaw(0, val, 750000);
        val = (2 * i) / 1024.0;
        dacBdata[i] = convertVoltsToRaw(1, val, 750000);
    }

    ret = pushDataToDAC(ctx, dacAdata, dacBdata, 1024, 1024, true);

    free(dacAdata);
    free(dacBdata);

    double (*adcData)[1024] = malloc(2 * sizeof(*adcData));

    checkCalibration(ctx);

    getSamples(ctx, adcData, 100000);

    printf("CHANNEL 1\n");

    for (int i = 0; i < 1024; i++)
    {
        printf("%lf\n",adcData[0][i]);
    }

    printf("\nCHANNEL 2\n");

    for (int i = 0; i < 1024; i++)
    {
       printf("%lf\n", adcData[1][i]);
    }

    ret = enableADCchannel(ctx, 0, false);
    ret = enableADCchannel(ctx, 1, false);
    ret = enableDACchannel(ctx, 0, false);
    ret = enableDACchannel(ctx, 1, false);

    ret = powerDown(ctx);

	return 0;
}