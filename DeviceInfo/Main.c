#include <stdio.h>
#include "iio.h"
#include <stdbool.h>
#include "iio_common.h"

#define MY_NAME "iio_info"

//detect whether a channel on a device is a scan element or not
static int dev_is_buffer_capable(const struct iio_device* dev)
{
    unsigned int i;

    for (i = 0; i < iio_device_get_channels_count(dev); i++) {
        struct iio_channel* chn = iio_device_get_channel(dev, i);

        if (iio_channel_is_scan_element(chn)) //  a channel that is a scan element is a channel that can generate samples (for an input channel) or receive samples (for an output channel) after being enabled.
            return true;
    }

    return false;
}


int main() {
    unsigned int i; 
    int ret;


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
        printf("  [%zd] %s -- %s\n", i,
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
    struct iio_context* ctx = iio_create_context_from_uri(uri);
    iio_context_info_list_free(info);
    iio_scan_context_destroy(scan_ctx);
    if (!ctx) { //error handling
        printf("Failed to create context\n");
        return 1;
    }

    // Print some info about what we connected to
    printf("Connected! Context info:\n");
    printf("  Description: %s\n", iio_context_get_description(ctx));
    printf("  Devices found: %u\n", iio_context_get_devices_count(ctx));
    printf("Backend description string: %s\n\n",
        iio_context_get_description(ctx));

    // (all code below this point copied from iio_info.c). Adapted to run on Windows

    // ATTRIBUTES (the data structures "context", "device", and "channel" all have attributes = parameters associated with them
    // print the number of attributes the context you found has
    unsigned int nb_ctx_attrs = iio_context_get_attrs_count(ctx);
    if (nb_ctx_attrs > 0)
        printf("IIO context has %u attributes:\n", nb_ctx_attrs);

    // for each context attribute print the name of the attribute and the value associated with it
    for (i = 0; i < nb_ctx_attrs; i++) {
        const char* key, * value;

        ret = iio_context_get_attr(ctx, i, &key, &value);
        if (ret == 0)
            printf("\t%s: %s\n", key, value);
        else {
            char err_str[1024];
            iio_strerror(-ret, err_str, sizeof(err_str));
            fprintf(stderr, "\tUnable to read IIO context attributes: %s\n",
                err_str);
        }
    }

    // DEVICES (below code copied from iio_info.c)
    unsigned int nb_devices = iio_context_get_devices_count(ctx);
    printf("\nIIO context has %u devices:\n\n", nb_devices);
    char* buf = malloc(BUF_SIZE);
    
    for (i = 0; i < nb_devices; i++) {
        const struct iio_device* dev = iio_context_get_device(ctx, i);
        const char* name = iio_device_get_name(dev);
        const char* label = iio_device_get_label(dev);
        printf("\t%s:", iio_device_get_id(dev));
        if (name)
            printf(" %s", name);
        if (label)
            printf(" (label: %s)", label);
        if (dev_is_buffer_capable(dev))
            printf(" (buffer capable)"); //  a channel that is a scan element (buffer capable) is a channel that can generate samples (for an input channel) or receive samples (for an output channel) after being enabled.
        printf("\n");

        // CHANNELS (look at channels on each device)
        unsigned int nb_channels = iio_device_get_channels_count(dev);
        printf("\t\t%u channels found:\n", nb_channels);

        // go thorugh channels on each device
        unsigned int j;
        for (j = 0; j < nb_channels; j++) {
            struct iio_channel* ch = iio_device_get_channel(dev, j);
            const char* type_name;

            // determine if a channel is an input or an output
            if (iio_channel_is_output(ch)) 
                type_name = "output";
            else
                type_name = "input";

            name = iio_channel_get_name(ch);
            printf("\t\t\t%s: %s (%s)",
                iio_channel_get_id(ch),
                name ? name : "", type_name);

            if (iio_channel_get_type(ch) == IIO_CHAN_TYPE_UNKNOWN)
                printf(", WARN:iio_channel_get_type()=UNKNOWN");

            if (iio_channel_is_scan_element(ch)) {
                const struct iio_data_format* format =
                    iio_channel_get_data_format(ch);
                char sign = format->is_signed ? 's' : 'u';
                char repeat[12] = "";

                if (format->is_fully_defined)
                    sign += 'A' - 'a';

                if (format->repeat > 1)
                    snprintf(repeat, sizeof(repeat), "X%u",
                        format->repeat);

                printf(", index: %lu, format: %ce:%c%u/%u%s>>%u)\n",
                    iio_channel_get_index(ch),
                    format->is_be ? 'b' : 'l',
                    sign, format->bits,
                    format->length, repeat,
                    format->shift);
            }
            else {
                printf(")\n");
            }

            unsigned int nb_attrs = iio_channel_get_attrs_count(ch);
            if (!nb_attrs)
                continue;

            printf("\t\t\t%u channel-specific attributes found:\n",
                nb_attrs);

            unsigned int k;
            for (k = 0; k < nb_attrs; k++) {
                const char* attr = iio_channel_get_attr(ch, k);
                ret = (int)iio_channel_attr_read(ch,
                    attr, buf, BUF_SIZE);

                printf("\t\t\t\tattr %2u: %s ", k, attr);

                if (ret > 0) {
                    printf("value: %s\n", buf);
                } else {
                    iio_strerror(-ret, buf, BUF_SIZE);
                    printf("ERROR: %s\n", buf);
                }
            }
        }
 
        unsigned int nb_attrs = iio_device_get_attrs_count(dev);
        if (nb_attrs) {
            printf("\t\t%u device-specific attributes found:\n",
                    nb_attrs);
            for (j = 0; j < nb_attrs; j++) {
                const char *attr = iio_device_get_attr(dev, j);
                ret = (int) iio_device_attr_read(dev,
                        attr, buf, BUF_SIZE);
 
                printf("\t\t\t\tattr %2u: %s ",
                        j, attr);
 
                if (ret > 0) {
                    printf("value: %s\n", buf);
                } else {
                    iio_strerror(-ret, buf, BUF_SIZE);
                    printf("ERROR: %s\n", buf);
                }
            }
        }
 
        nb_attrs = iio_device_get_buffer_attrs_count(dev);
        if (nb_attrs) {
            printf("\t\t%u buffer-specific attributes found:\n",
                    nb_attrs);
            for (j = 0; j < nb_attrs; j++) {
                const char *attr = iio_device_get_buffer_attr(dev, j);
                ret = (int) iio_device_buffer_attr_read(dev,
                        attr, buf, BUF_SIZE);
 
                printf("\t\t\t\tattr %2u: %s ",
                        j, attr);
 
                if (ret > 0) {
                    printf("value: %s\n", buf);
                } else {
                    iio_strerror(-ret, buf, BUF_SIZE);
                    printf("ERROR: %s\n", buf);
                }
            }
        }
 
        nb_attrs = iio_device_get_debug_attrs_count(dev);
        if (nb_attrs) {
            printf("\t\t%u debug attributes found:\n", nb_attrs);
            for (j = 0; j < nb_attrs; j++) {
                const char *attr =
                    iio_device_get_debug_attr(dev, j);
 
                ret = (int) iio_device_debug_attr_read(dev,
                        attr, buf, BUF_SIZE);
                printf("\t\t\t\tdebug attr %2u: %s ",
                        j, attr);
                if (ret > 0) {
                    printf("value: %s\n", buf);
                } else {
                    iio_strerror(-ret, buf, BUF_SIZE);
                    printf("ERROR: %s\n", buf);
                }
            }
        }
 
        const struct iio_device *trig;
        ret = iio_device_get_trigger(dev, &trig);
        if (ret == 0) {
            if (trig == NULL) {
                printf("\t\tNo trigger assigned to device\n\n");
            } else {
                name = iio_device_get_name(trig);
                printf("\t\tCurrent trigger: %s(%s)\n",
                        iio_device_get_id(trig),
                        name ? name : "");
            }
        } else if (ret == -ENOENT) {
            printf("\t\tNo trigger on this device\n\n");
        } else if (ret < 0) {
            iio_strerror(-ret, buf, BUF_SIZE);
            printf("ERROR: checking for trigger : %s\n", buf);
        }
    }


    // free allocated memory
    free(buf);

    iio_context_destroy(ctx);
    printf("\nDone.\n");
    return 0;
}