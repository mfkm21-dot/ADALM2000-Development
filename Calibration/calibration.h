#include <stdbool.h>
#include "iio.h"

#define NUM_CALIBOFFSET_SAMPLES 100000
#define NUM_CALIBGAIN_SAMPLES 150000

#define HIGH_MIN -2.5
#define HIGH_MAX 2.5



typedef enum CALIBRATION_MODE {
	ADC_REF1,
	ADC_REF2,
	ADC_GND,
	DAC,
	NONE
} calibration_mode;

int adcReset(struct iio_context* ctx);
int dacStop(struct iio_context* ctx);
int dacReset(struct iio_context* ctx);

int enableADCchannel(struct iio_context* ctx, int adcChIndex, bool enable);
int enableDACchannel(struct iio_context* ctx, int dacChIndex, bool enable);
void getSamples(struct iio_context* ctx, int16_t adcData[2][1024], double adcSampleRate);
int checkCalibration(struct iio_context* ctx);
int16_t convVoltsToRaw(double voltage, double vlsb, double filterCompensation);
int16_t convertVoltsToRaw(unsigned int channel, double voltage, double samplerate);
int pushDataToDAC(struct iio_conext* ctx, int16_t dacAdata[], int16_t dacBdata[], int dacAsize, int dacBsize, bool dmaSync);
int setAdcSamplerate(struct iio_context* ctx, double samplerate);
int setDacSamplerate(struct iio_context* ctx, int chIndex, double samplerate);
int setCalibrationMode(struct iio_device* dev, int mode);
double getFilterCompensation(int samplerate);
double convRawToVolts(int sample, double correctionGain,
	double hw_gain, double filterCompensation, double offset);
double processSample(int16_t sample, unsigned int channel, double samplerate, bool processing);
double average(double* data, size_t numElements);
void convertChannelHostFormat(struct iio_channel* ch, int16_t* avg, int16_t* src);
int setAdcCalibOffset(struct iio_channel* channel, struct iio_channel* ad5625channel, int channel_index, int raw_offset);
int convertVoltsToRawVerticalOffset(int channel_index, double vertOffset);
int setVerticalOffset(struct iio_channel* ad5625channel, int channel_index, double vertOffset);
int fine_tune(size_t span, struct iio_device* adc, struct iio_device* adc_fabric, struct iio_channel* ch0, struct iio_channel* ch1, struct iio_channel* ad5625ch0,
	struct iio_channel* ad5625ch1, int16_t centerVal0, int16_t centerVal1, size_t num_samples);

int setRange(struct iio_context* ctx, int channel_index, int min, int max);
int setAdcInCalibMode(struct iio_context* ctx);
int configAdcSamplerate(struct iio_context* ctx);
int calibrateADCoffset(struct iio_context* ctx);
int calibrateADCgain(struct iio_context* ctx);
int updateAdcCorrections(struct iio_context* ctx);
int restoreAdcFromCalibMode(struct iio_context* ctx);

int calibrateADC(struct iio_context* ctx);
int calibrateDAC(struct iio_context* ctx);
int calibrateAll(struct iio_context* ctx);


