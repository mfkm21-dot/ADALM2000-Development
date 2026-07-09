#include <stdio.h>
#include <stdbool.h>
#include "iio.h"
#include <windows.h>
#include <math.h>
#include "calibration.h"

bool m_adc_calibrated = false;
double m_adc_calib_gain[2];
double m_input_range[2];
int m_adc_hw_vert_offset[2];
int m_adc_hw_offset_raw[2];
int m_adc_calib_offset[2];
double m_adc_ch0_offset;
double m_adc_ch1_offset;
int m_dac_a_ch_offset;
int m_dac_b_ch_offset;
double m_dac_a_ch_vlsb;
double m_dac_b_ch_vlsb;
int m_adc_kernel_buffers;

struct iio_buffer* dacA_GlobalBuffer = NULL;
struct iio_buffer* dacB_GlobalBuffer = NULL;

int adcReset(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* adc_trigger = iio_context_find_device(ctx, "m2k-adc-trigger");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* adc_trig_ch4 = iio_device_find_channel(adc_trigger, "voltage4", false);
	struct iio_channel* adc_trig_ch5 = iio_device_find_channel(adc_trigger, "voltage5", false);
	struct iio_channel* fabric_ch0in = iio_device_find_channel(fabric, "voltage0", false);
	struct iio_channel* fabric_ch1in = iio_device_find_channel(fabric, "voltage1", false);
	struct iio_channel* ad5625_ch2 = iio_device_find_channel(ad5625, "voltage2", true);
	struct iio_channel* ad5625_ch3 = iio_device_find_channel(ad5625, "voltage3", true);

	int ret;

	ret = iio_device_attr_write_longlong(adc, "oversampling_ratio", 1);
	ret = iio_device_attr_write_double(adc, "sampling_frequency", 1e8);

	ret = iio_channel_attr_write(adc_trig_ch4, "mode", "always");
	ret = iio_channel_attr_write(fabric_ch0in, "gain", "low");
	ret = iio_channel_attr_write_longlong(ad5625_ch2, "raw", 2031);
	ret = iio_channel_attr_write_double(adc_ch0, "calibscale", 1);
	ret = iio_channel_attr_write_longlong(ad5625_ch2, "raw", 2048);
	ret = iio_channel_attr_write_longlong(ad5625_ch2, "raw", 2048);

	ret = iio_channel_attr_write(adc_trig_ch5, "mode", "always");
	ret = iio_channel_attr_write(fabric_ch1in, "gain", "low");
	ret = iio_channel_attr_write_longlong(ad5625_ch3, "raw", 2044);
	ret = iio_channel_attr_write_double(adc_ch1, "calibscale", 1);
	ret = iio_channel_attr_write_longlong(ad5625_ch3, "raw", 2048);
	ret = iio_channel_attr_write_longlong(ad5625_ch3, "raw", 2048);

	ret = iio_device_set_kernel_buffers_count(adc, 4);

	return ret;
}


int dacStop(struct iio_context* ctx)
{
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");

	struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
	struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);

	int ret;

	ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", true);
	ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", true);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", true);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", true);

	return ret;
}


int dacReset(struct iio_context* ctx)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");

	int ret;

	ret = dacStop(ctx);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	ret = iio_device_attr_write_double(dacA, "sampling_frequency", 7.5e7);
	ret = iio_device_attr_write_longlong(dacA, "oversampling_ratio", 1);
	ret = iio_device_set_kernel_buffers_count(dacA, 4);

	ret = iio_device_attr_write_double(dacB, "sampling_frequency", 7.5e7);
	ret = iio_device_attr_write_longlong(dacB, "oversampling_ratio", 1);
	ret = iio_device_set_kernel_buffers_count(dacB, 4);

	return ret;
}

int setCalibrationMode(struct iio_device* dev, calibration_mode mode)
{
	int ret;

	switch (mode) {
	case ADC_GND:
		ret = iio_device_attr_write(dev, "calibration_mode", "adc_gnd");
		break;
	case ADC_REF1:
		ret = iio_device_attr_write(dev, "calibration_mode", "adc_ref1");
		break;
	case ADC_REF2:
		ret = iio_device_attr_write(dev, "calibration_mode", "adc_ref2");
		break;
	case DAC:
		ret = iio_device_attr_write(dev, "calibration_mode", "dac");
		break;
	case NONE:
		ret = iio_device_attr_write(dev, "calibration_mode", "none");
		break;
	default:
		break;
	}

	return ret;
}




double getAdcFilterCompensation(double freq) {
	if (freq == 1e8) return 1.00;
	if (freq == 1e7) return 1.05;
	if (freq == 1e6) return 1.10;
	if (freq == 1e5) return 1.15;
	if (freq == 1e4) return 1.20;
	if (freq == 1e3) return 1.26;
	return 1.00; // Default fallback
}
		

double convRawToVolts(int16_t sample, double correctionGain,
	double hw_gain, double filterCompensation, double offset)
{
	// TO DO: explain this formula
	return ((sample * 0.78) / ((1u << 11u) * 1.3 * hw_gain) *
		correctionGain * filterCompensation) + offset;
}

double processSample(int16_t sample, unsigned int channel, double samplerate, bool processing)
{
	if (processing) {
		return convRawToVolts(sample,
			m_adc_calib_gain[channel],
			m_input_range[channel],
			getAdcFilterCompensation(samplerate),
			-m_adc_hw_vert_offset[channel]);
	}
	else {
		return (double)sample;
	}
}

int16_t processRawSample(int16_t value)
{
	/* 12-bit DAC values must be 16-bit MSB aligned. */
	return ((-value) << 4);
}

double average(double* data, int numElements)
{
	double sum = 0;

	for (size_t i = 0; i < numElements; i++)
		sum += data[i];

	return (sum / (double)numElements);
}


void convertChannelHostFormat(struct iio_channel* ch, int16_t* avg, int16_t* src)
{
	iio_channel_convert(ch, (void*)avg, (const void*)src);
}


int setAdcCalibOffset(struct iio_channel* adcChannel, struct iio_channel* ad5625Channel, int channel_index,int raw_offset) {
	int ret;

	const int rawVertOffset = m_adc_hw_offset_raw[channel_index] - m_adc_calib_offset[channel_index];
	
	ret = iio_channel_attr_write_longlong(adcChannel, "calibbias", raw_offset);
	if (ret < 0) {
		printf("write attribute failed");
		return -1;
	}
	m_adc_calib_offset[channel_index] = raw_offset;

	int hw_offset_raw = rawVertOffset + m_adc_calib_offset[channel_index];

	ret = iio_channel_attr_write_longlong(ad5625Channel, "raw", hw_offset_raw);
	if (ret < 0) {
		printf("write attribute failed\n");
		return -1;
	}

	m_adc_hw_offset_raw[channel_index] = hw_offset_raw;
	return 0;
}

int convertVoltsToRawVerticalOffset(int channel_index,double vertOffset)
{

	double gain = 1.3;
	double vref = 1.2;
	double hw_range_gain = m_input_range[channel_index];
	return (int)(vertOffset * (1u << 12u) * hw_range_gain * gain / 2.693 / vref);
}

int setVerticalOffset(struct iio_channel* ad5625channel, int channel_index, double vertOffset) {
	int ret;
	
	int raw_vert_offset = convertVoltsToRawVerticalOffset(channel_index,vertOffset);
	m_adc_hw_vert_offset[channel_index] = vertOffset;
	const int hw_offset_raw = raw_vert_offset + m_adc_calib_offset[channel_index];
	ret = iio_channel_attr_write_longlong(ad5625channel, "raw", hw_offset_raw);
	if (ret < 0) {
		printf("write attribute failed\n");
		return -1;
	}
	m_adc_hw_offset_raw[channel_index] = hw_offset_raw;
	return 0;

}

int fine_tune(size_t span, struct iio_device* adc, struct iio_device* fabric, struct iio_channel* adc_ch0, struct iio_channel* adc_ch1, struct iio_channel* ad5625_ch2, 
		struct iio_channel* ad5625_ch3, int16_t centerVal0, int16_t centerVal1, size_t num_samples)
{
	int16_t* candidateOffsets0 = malloc((span + 1) * sizeof(int16_t));
	int16_t* candidateOffsets1 = malloc((span + 1) * sizeof(int16_t));
	double* averagesCh0 = malloc((span + 1) * sizeof(double));
	double* averagesCh1 = malloc((span + 1) * sizeof(double));
	char* ptr = NULL;

	double (*adcOffsetData)[NUM_CALIBOFFSET_SAMPLES] = malloc(2 * sizeof(*adcOffsetData));
	if (adcOffsetData == NULL) {
		fprintf(stderr, "Memory allocation failed\n");
		return -1;
	}
	char errorBuffer[256];

	double minAvg0, minAvg1;
	double ch_data[15];
	int16_t offset0, offset1;
	unsigned int i, i0 = 0, i1 = 0;
	int ret;

	offset0 = centerVal0 - (int16_t)span / 2;
	offset1 = centerVal1 - (int16_t)span / 2;
	candidateOffsets0[0] = offset0;
	candidateOffsets1[0] = offset1;
	setAdcCalibOffset(adc_ch0, ad5625_ch2, 0, offset0);
	setAdcCalibOffset(adc_ch1, ad5625_ch3, 1, offset1);
	offset0++;
	offset1++;

	Sleep(5);

	struct iio_buffer* buffer = iio_device_create_buffer(adc, NUM_CALIBOFFSET_SAMPLES, false);
	
	char* start = iio_buffer_start(buffer);
	char* end = iio_buffer_end(buffer);
	ptrdiff_t step = iio_buffer_step(buffer);

	i = 0;

	for (i = 0; i < span + 1; i++) {
		if (i < span) {
			candidateOffsets0[i + 1] = offset0;
			candidateOffsets1[i + 1] = offset1;
		}

		setAdcCalibOffset(adc_ch0, ad5625_ch2, 0, offset0);
		setAdcCalibOffset(adc_ch1, ad5625_ch3, 1, offset1);
		offset0++;
		offset1++;

		// Allow some time for the voltage to settle
		Sleep(5);
		
		ret = iio_buffer_refill(buffer);
		if (ret < 0) {
			iio_strerror(-(int)ret, errorBuffer, sizeof(errorBuffer));
			printf("Error message: %s\n", errorBuffer);
		}
		int j = 0;
		for (char* p = start; p < end; p += step) {
			int16_t* samples = (int16_t*)p;

			adcOffsetData[0][j] = processSample(samples[0], 0, 1e8, false);
			adcOffsetData[1][j] = processSample(samples[1], 1, 1e8, false);
			j++;
		}


		averagesCh0[i] = fabs(average(adcOffsetData[0], NUM_CALIBOFFSET_SAMPLES));
		averagesCh1[i] = fabs(average(adcOffsetData[1], NUM_CALIBOFFSET_SAMPLES));
		//printf("average %d =  %lf\n", i, averagesCh1[i]);
	}

	iio_buffer_destroy(buffer);

	minAvg0 = averagesCh0[0];
	minAvg1 = averagesCh1[0];

	for (unsigned int i = 1; i < span + 1; i++) {
		if (averagesCh0[i] < minAvg0) {
			minAvg0 = averagesCh0[i];
			i0 = i;
		}
		if (averagesCh1[i] < minAvg1) {
			minAvg1 = averagesCh1[i];
			i1 = i;
		}
	}

	setCalibrationMode(fabric,NONE);

	m_adc_ch0_offset = candidateOffsets0[i0];
	m_adc_ch1_offset = candidateOffsets1[i1];

	setAdcCalibOffset(adc_ch0, ad5625_ch2, 0, m_adc_ch0_offset);
	setAdcCalibOffset(adc_ch1, ad5625_ch3, 1, m_adc_ch1_offset);

	free(candidateOffsets0);
	free(candidateOffsets1);
	free(averagesCh0);
	free(averagesCh1);
	free(adcOffsetData);

	return ret;
}

int setRange(struct iio_context* ctx, int channel_index, int min, int max)
{
	struct iio_device* adc_fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_channel* chn0 = iio_device_find_channel(adc_fabric, "voltage0", false);
	struct iio_channel* chn1 = iio_device_find_channel(adc_fabric, "voltage1", false);
	struct iio_channel* channel = NULL;

	if (channel_index = 0) channel = chn0;
	else channel = chn1;

	iio_channel_enable(channel);

	int ret;

	if ((min >= HIGH_MIN) && (max <= HIGH_MAX)) {
		//range is 2.5V
		ret = iio_channel_attr_write(channel, "gain", "high");
	}
	else {
		//range is 25V
		ret = iio_channel_attr_write(channel, "gain", "low");
	}
	//ret &= setVerticalOffset(of, channel_index, offset);
	return ret;
}

int setAdcInCalibMode(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* adc_trigger = iio_context_find_device(ctx, "m2k-adc-trigger");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* adc_trig_ch4 = iio_device_find_channel(adc_trigger, "voltage4", false);
	struct iio_channel* adc_trig_ch5 = iio_device_find_channel(adc_trigger, "voltage5", false);
	struct iio_channel* adc_trig_ch6 = iio_device_find_channel(adc_trigger, "voltage6", false);
	struct iio_channel* ad5625_ch2 = iio_device_find_channel(ad5625, "voltage2", true);
	struct iio_channel* ad5625_ch3 = iio_device_find_channel(ad5625, "voltage3", true);

	int ret;

	ret = iio_channel_attr_write(adc_trig_ch4, "mode", "always");
	ret = iio_channel_attr_write(adc_trig_ch5, "mode", "always");

	ret = setVerticalOffset(ad5625_ch2, 0, 0);
	ret = setVerticalOffset(ad5625_ch3, 1, 0);

	ret = iio_channel_attr_write(adc_trig_ch6, "logic_mode", "a");

	ret = iio_channel_attr_write_double(adc_ch0, "calibscale", 1);
	ret = iio_channel_attr_write_double(adc_ch1, "calibscale", 1);

	enableADCchannel(ctx, 0, true);
	enableADCchannel(ctx, 1, true);

	ret = iio_device_set_kernel_buffers_count(adc, 1);

	return ret;
}

int configAdcSamplerate(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");

	int ret;

	ret = iio_device_attr_write_double(adc, "sampling_frequency", 1e8);
	ret = iio_device_attr_write_longlong(adc, "oversampling_ratio", 1);

	return ret;
}

int setAdcSamplerate(struct iio_context* ctx, double samplerate)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");

	int ret;

	ret = iio_device_attr_write_double(adc, "sampling_frequency", samplerate);

	return ret;
}

int configDacSamplerate(struct iio_context* ctx)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");

	int ret;

	ret = iio_device_attr_write_double(dacA, "sampling_frequency", 7.5e7);
	ret = iio_device_attr_write_longlong(dacA, "oversampling_ratio", 1);

	ret = iio_device_attr_write_double(dacB, "sampling_frequency", 7.5e7);
	ret = iio_device_attr_write_longlong(dacB, "oversampling_ratio", 1);

	return ret;
}

int setDacSamplerate(struct iio_context* ctx, int chIndex, double samplerate)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");

	int ret;

	switch (chIndex)
	{
	case 0:
		ret = iio_device_attr_write_double(dacA, "sampling_frequency", samplerate);
		break;
	case 1:
		ret = iio_device_attr_write_double(dacB, "sampling_frequency", samplerate);
		break;
	default:
		ret = -1;
		break;
	}

	return ret;
}

int calibrateADCoffset(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* ad5625_ch2 = iio_device_find_channel(ad5625, "voltage2", true);
	struct iio_channel* ad5625_ch3 = iio_device_find_channel(ad5625, "voltage3", true);

	int ret;
	int i;
	double gain = 1.3;
	double range = 3.192;

	char errorBuffer[256];

	double (*adcOffsetData)[NUM_CALIBOFFSET_SAMPLES] = malloc(2 * sizeof(*adcOffsetData));
	if (adcOffsetData == NULL) {
		fprintf(stderr, "Memory allocation failed\n");
		return -1;
	}

	ret = setCalibrationMode(fabric, ADC_GND);

	ret = setVerticalOffset(ad5625_ch2, 0, 0);
	ret = setAdcCalibOffset(adc_ch0, ad5625_ch2, 0, 2048);
	ret = setVerticalOffset(ad5625_ch3, 1, 0);
	ret = setAdcCalibOffset(adc_ch1, ad5625_ch3, 1, 2048);

	Sleep(50);

	struct iio_buffer* offsetBuffer = iio_device_create_buffer(adc, NUM_CALIBOFFSET_SAMPLES, false);
	ret = iio_buffer_refill(offsetBuffer);
	if (ret < 0) {
		iio_strerror(-(int)ret, errorBuffer, sizeof(errorBuffer));
		printf("Error message: %s\n", errorBuffer);
	}

	char* start = iio_buffer_start(offsetBuffer);
	char* end = iio_buffer_end(offsetBuffer);
	ptrdiff_t step = iio_buffer_step(offsetBuffer);

	i = 0;

	for (char* p = start; p < end; p += step) {
		int16_t* samples = (int16_t*)p;

		adcOffsetData[0][i] = processSample(samples[0], 0, 1e8, false);
		adcOffsetData[1][i] = processSample(samples[1], 1, 1e8, false);
		i++;
	}

	iio_buffer_destroy(offsetBuffer);
	//average the 100000 measurements
	int16_t ch0_avg = average(adcOffsetData[0], NUM_CALIBOFFSET_SAMPLES);
	int16_t ch1_avg = average(adcOffsetData[1], NUM_CALIBOFFSET_SAMPLES);

	free(adcOffsetData);

	int16_t temp;

	temp = ch0_avg;
	convertChannelHostFormat(adc_ch0, &ch0_avg, &temp);
	temp = ch1_avg;
	convertChannelHostFormat(adc_ch1, &ch1_avg, &temp);

	double voltage0 = convRawToVolts(ch0_avg, m_adc_calib_gain[0], 1, 1, 0);
	double voltage1 = convRawToVolts(ch1_avg, m_adc_calib_gain[1], 1, 1, 0);

	m_adc_ch0_offset = (int)(2048 - ((voltage0 * 4096 * gain) / range));
	m_adc_ch1_offset = (int)(2048 - ((voltage1 * 4096 * gain) / range));

	ret = fine_tune(20, adc, fabric, adc_ch0, adc_ch1, ad5625_ch2, ad5625_ch3, m_adc_ch0_offset, m_adc_ch1_offset, NUM_CALIBOFFSET_SAMPLES);

	return ret;
}

int calibrateADCgain(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);

	double vref1 = 0.46172;
	const unsigned int num_samples = 150000u;
	double avg0, avg1;

	int ret;
	int i;

	char errorBuffer[256];

	double (*adcGainData)[NUM_CALIBGAIN_SAMPLES] = malloc(2 * sizeof(*adcGainData));
	if (adcGainData == NULL) {
		fprintf(stderr, "Memory allocation failed\n");
		return -1;
	}

	setCalibrationMode(fabric, ADC_REF1);

	struct iio_buffer* gainBuffer = iio_device_create_buffer(adc, NUM_CALIBGAIN_SAMPLES, false);
	ret = iio_buffer_refill(gainBuffer);
	if (ret < 0) {
		iio_strerror(-(int)ret, errorBuffer, sizeof(errorBuffer));
		printf("Error message: %s\n", errorBuffer);
		return -1;
	}

	char* start = iio_buffer_start(gainBuffer);
	char* end = iio_buffer_end(gainBuffer);
	ptrdiff_t step = iio_buffer_step(gainBuffer);

	i = 0;

	for (char* p = start; p < end; p += step) {
		int16_t* samples = (int16_t*)p;

		adcGainData[0][i] = processSample(samples[0], 0, 1e8, false);
		adcGainData[1][i] = processSample(samples[1], 1, 1e8, false);
		i++;
	}

	iio_buffer_destroy(gainBuffer);

	int16_t ch0_avg = average(adcGainData[0], NUM_CALIBGAIN_SAMPLES);
	int16_t ch1_avg = average(adcGainData[1], NUM_CALIBGAIN_SAMPLES);

	int16_t temp;

	temp = ch0_avg;
	convertChannelHostFormat(adc_ch0, &ch0_avg, &temp);
	temp = ch1_avg;
	convertChannelHostFormat(adc_ch1, &ch1_avg, &temp);

	avg0 = convRawToVolts(ch0_avg, m_adc_calib_gain[0], 1, 1, 0);
	avg1 = convRawToVolts(ch1_avg, m_adc_calib_gain[1], 1, 1, 0);

	m_adc_calib_gain[0] = vref1 / avg0;
	m_adc_calib_gain[1] = vref1 / avg1;

	setCalibrationMode(fabric, NONE);

	return ret;

}

int updateAdcCorrections(struct iio_context* ctx)
{
	int ret;

	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* ad5625_ch2 = iio_device_find_channel(ad5625, "voltage2", true);
	struct iio_channel* ad5625_ch3 = iio_device_find_channel(ad5625, "voltage3", true);

	ret = setAdcCalibOffset(adc_ch0, ad5625_ch2, 0, m_adc_ch0_offset);
	ret = setAdcCalibOffset(adc_ch1, ad5625_ch3, 1, m_adc_ch1_offset);
	ret = iio_channel_attr_write_double(adc_ch0, "calibscale", m_adc_calib_gain[0]);
	ret = iio_channel_attr_write_double(adc_ch1, "calibscale", m_adc_calib_gain[1]);

	return ret;
}

int restoreAdcFromCalibMode(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* adc_trigger = iio_context_find_device(ctx, "m2k-adc-trigger");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* adc_trig_ch4 = iio_device_find_channel(adc_trigger, "voltage4", false);
	struct iio_channel* adc_trig_ch5 = iio_device_find_channel(adc_trigger, "voltage5", false);
	struct iio_channel* adc_trig_ch6 = iio_device_find_channel(adc_trigger, "voltage6", false);
	struct iio_channel* ad5625_ch2 = iio_device_find_channel(ad5625, "voltage2", true);
	struct iio_channel* ad5625_ch3 = iio_device_find_channel(ad5625, "voltage3", true);

	int ret;

	ret = iio_device_set_kernel_buffers_count(adc, 4);

	ret = iio_channel_attr_write(adc_trig_ch4, "mode", "always");
	ret = iio_channel_attr_write(adc_trig_ch5, "mode", "always");

	ret = iio_channel_attr_write(adc_trig_ch6, "logic_mode", "a");

	configAdcSamplerate(ctx);

	setVerticalOffset(ad5625_ch2, 0, m_adc_hw_vert_offset[0]);
	setVerticalOffset(ad5625_ch3, 1, m_adc_hw_vert_offset[1]);

	enableADCchannel(ctx, 0, true);
	enableADCchannel(ctx, 1, true);

	return ret;
}

int calibrateADC(struct iio_context* ctx)
{
	int ret;
	int i;
	double gain = 1.3;
	double range = 3.192;

	char errorBuffer[256];

	m_adc_calib_gain[0] = 1.0;
	m_adc_calib_gain[1] = 1.0;
	m_dac_a_ch_vlsb = 0;
	m_dac_b_ch_vlsb = 1;
	m_input_range[0] = 0.02017; // for PLUS_MINUS_25V (need to check on this!!)
	m_input_range[1] = 0.02017; // for PLUS_MINUS_25V (need to check on this!!)
	m_adc_hw_vert_offset[0] = 0;
	m_adc_hw_vert_offset[1] = 0;
	m_adc_hw_offset_raw[0] = 2048;
	m_adc_hw_offset_raw[1] = 2048;
	m_adc_calib_offset[0] = 2048;
	m_adc_calib_offset[1] = 2048;

	ret = setAdcInCalibMode(ctx);
	ret = configAdcSamplerate(ctx);
	ret = calibrateADCoffset(ctx);
	ret = calibrateADCgain(ctx);
	ret = updateAdcCorrections(ctx);
	ret = restoreAdcFromCalibMode(ctx);

	return ret;

}

int setDacInCalibMode(struct iio_context* ctx)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");

	struct iio_channel* dacA_ch0 = iio_device_find_channel(dacA, "voltage0", true);
	struct iio_channel* dacB_ch0 = iio_device_find_channel(dacB, "voltage0", true);
	struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
	struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);


	int ret;

	ret = iio_device_attr_write_double(dacA, "calibscale", 1.0);
	ret = iio_device_attr_write_double(dacB, "calibscale", 1.0);

	iio_channel_enable(dacA_ch0);
	iio_channel_enable(dacB_ch0);

	ret = iio_device_set_kernel_buffers_count(dacA, 1);
	ret = iio_device_set_kernel_buffers_count(dacB, 1);

	ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", false);
	ret = iio_device_attr_write_bool(dacA, "dma_sync", false);

	ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", false);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	return ret;
}

int enableADCchannel(struct iio_context* ctx, int adcChIndex, bool enable)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	
	int ret;

	if (enable)
	{
		switch (adcChIndex)
		{
		case 0:
			iio_channel_enable(adc_ch0);
			ret = 0;
			break;
		case 1:
			iio_channel_enable(adc_ch1);
			ret = 0;
			break;
		default:
			ret = -1;
			break;
		}
	}
	else
	{
		switch (adcChIndex)
		{
		case 0:
			iio_channel_disable(adc_ch0);
			ret = 0;
			break;
		case 1:
			iio_channel_disable(adc_ch1);
			ret = 0;
			break;
		default:
			ret = -1;
			break;
		}
	}

	return ret;
}


int enableDACchannel(struct iio_context* ctx, int dacChIndex, bool enable)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");

	struct iio_channel* dacA_ch0 = iio_device_find_channel(dacA, "voltage0", true);
	struct iio_channel* dacB_ch0 = iio_device_find_channel(dacB, "voltage0", true);
	struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
	struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);
	
	int ret;

	if (enable)
	{
		switch (dacChIndex)
		{
		case 0:
			ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", false);
			ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
			iio_channel_enable(dacA_ch0);
			break;

		case 1:
			ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", false);
			ret = iio_device_attr_write_bool(dacB, "dma_sync", false);
			iio_channel_enable(dacB_ch0);
			break;

		default:
			ret = -1;
			break;
		}
	}
	else
	{
		switch (dacChIndex)
		{
		case 0:
			ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", false);
			ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
			iio_channel_disable(dacA_ch0);
			break;

		case 1:
			ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", false);
			ret = iio_device_attr_write_bool(dacB, "dma_sync", false);
			iio_channel_disable(dacB_ch0);
			break;

		default:
			ret = -1;
			break;
		}
	}

	return ret;
}

int16_t convVoltsToRaw(double voltage, double vlsb, double filterCompensation)
{
	return (short)(((voltage * (-1 * (1 / vlsb)) - 0.5) / filterCompensation)) << 4;
}


double getDacFilterCompensation(double freq) {
	if (freq == 75e6) return 1.00;
	if (freq == 75e5) return 1.525879;
	if (freq == 75e4) return 1.164153;
	if (freq == 75e3) return 1.776357;
	if (freq == 75e2) return 1.355253;
	if (freq == 75e1) return 1.033976;
	return 1.0; // Default case
}


int16_t convertVoltsToRaw(unsigned int channel, double voltage, double samplerate)
{
	double m_dac_default_vlsb = 10.0 / ((double)(1 << 12) - 1);

	return convVoltsToRaw(voltage, m_dac_default_vlsb,
		getDacFilterCompensation(samplerate));
}

int updateDacCorrections(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* ad5625_ch0 = iio_device_find_channel(ad5625, "voltage0", true);
	struct iio_channel* ad5625_ch1 = iio_device_find_channel(ad5625, "voltage1", true);

	int ret;

	ret = iio_channel_attr_write_longlong(ad5625_ch0, "raw", m_dac_a_ch_offset);
	ret = iio_channel_attr_write_longlong(ad5625_ch1, "raw", m_dac_b_ch_offset);

	ret = iio_channel_attr_write_double(adc_ch0, "calibscale", m_adc_calib_gain[0]);
	ret = iio_channel_attr_write_double(adc_ch1, "calibscale", m_adc_calib_gain[1]);

	double m_dac_default_vlsb = 10.0 / ((double)(1 << 12) - 1);

    ret = iio_device_attr_write_double(dacA, "calibscale", m_dac_default_vlsb / m_dac_a_ch_vlsb);
	ret = iio_device_attr_write_double(dacB, "calibscale", m_dac_default_vlsb / m_dac_b_ch_vlsb);

	return ret;
}

int calibrateDACoffset(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* dacA_ch0 = iio_device_find_channel(dacA, "voltage0", true);
	struct iio_channel* dacB_ch0 = iio_device_find_channel(dacB, "voltage0", true);
	struct iio_channel* ad5625_ch0 = iio_device_find_channel(ad5625, "voltage0", true);
	struct iio_channel* ad5625_ch1 = iio_device_find_channel(ad5625, "voltage1", true);
	struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
	struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);

	int ret;

	setCalibrationMode(fabric, DAC);

	ret = iio_channel_attr_write_longlong(ad5625_ch0, "raw", 2048);
	ret = iio_channel_attr_write_longlong(ad5625_ch1, "raw", 2048);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", true);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", true);

	enableDACchannel(ctx, 0, true);
	enableDACchannel(ctx, 1, true);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", true);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", true);

	double (*dacOffsetData)[NUM_CALIBOFFSET_SAMPLES] = malloc(2 * sizeof(*dacOffsetData));
	if (dacOffsetData == NULL) {
		fprintf(stderr, "Memory allocation failed\n");
		return -1;
	}

	struct iio_buffer* buffer0 = iio_device_create_buffer(dacA, 256, true);
	struct iio_buffer* buffer1 = iio_device_create_buffer(dacB, 256, true);

	short* p_dat;
	int i = 0;

	for (p_dat = (short*)iio_buffer_start(buffer0); (p_dat < iio_buffer_end(buffer0));
		(short*)p_dat++, i++) {
		*p_dat = 0;
	}

	i = 0;
	for (p_dat = (short*)iio_buffer_start(buffer1); (p_dat < iio_buffer_end(buffer1));
		(short*)p_dat++, i++) {
		*p_dat = 0;
	}

	char errorBuffer[256];

	ret = iio_buffer_push(buffer0);
	ret = iio_buffer_push(buffer1);

	ret = iio_device_attr_write_bool(dacA, "dma_sync_start", true);
	ret = iio_device_attr_write_bool(dacB, "dma_sync_start", true);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", false);
	ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", false);

	Sleep(50);

	enableADCchannel(ctx, 0, true);
	enableADCchannel(ctx, 1, true);

	struct iio_buffer* offsetBuffer = iio_device_create_buffer(adc, NUM_CALIBOFFSET_SAMPLES, false);
	ret = iio_buffer_refill(offsetBuffer);

	char* start = iio_buffer_start(offsetBuffer);
	char* end = iio_buffer_end(offsetBuffer);
	ptrdiff_t step = iio_buffer_step(offsetBuffer);

	i = 0;

	for (char* p = start; p < end; p += step) {
		int16_t* samples = (int16_t*)p;

		dacOffsetData[0][i] = processSample(samples[0], 0, 1e8, false);
		dacOffsetData[1][i] = processSample(samples[1], 1, 1e8, false);
		i++;
	}

	enableADCchannel(ctx, 0, false);
	enableADCchannel(ctx, 1, false);

	iio_buffer_destroy(offsetBuffer);
	iio_buffer_destroy(buffer0);
	iio_buffer_destroy(buffer1);
	
	//average the 100000 measurements
	int16_t ch0_avg = average(dacOffsetData[0], NUM_CALIBOFFSET_SAMPLES);
	int16_t ch1_avg = average(dacOffsetData[1], NUM_CALIBOFFSET_SAMPLES);

	free(dacOffsetData);

	int16_t temp;

	temp = ch0_avg;
	convertChannelHostFormat(adc_ch0, &ch0_avg, &temp);
	temp = ch1_avg;
	convertChannelHostFormat(adc_ch1, &ch1_avg, &temp);

	double voltage0 = convRawToVolts(ch0_avg, m_adc_calib_gain[0], 1, 1, 0);
	double voltage1 = convRawToVolts(ch1_avg, m_adc_calib_gain[1], 1, 1, 0);

	m_dac_a_ch_offset = (int)(2048 - ((voltage0 * 9.06) / 0.002658));
	m_dac_b_ch_offset = (int)(2048 - ((voltage1 * 9.06) / 0.002658));

	ret = iio_channel_attr_write_longlong(ad5625_ch0, "raw", m_dac_a_ch_offset);
	ret = iio_channel_attr_write_longlong(ad5625_ch1, "raw", m_dac_b_ch_offset);

	dacStop(ctx);
	enableDACchannel(ctx, 0, false);
	enableDACchannel(ctx, 1, false);

	setCalibrationMode(fabric, NONE);

	return ret;
}

int pushDataToDAC(struct iio_conext* ctx, int16_t dacAdata[], int16_t dacBdata[], int dacAsize, int dacBsize, bool dmaSync)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");

	struct iio_buffer* dacA_buffer = iio_device_create_buffer(dacA, dacAsize, true);
	struct iio_buffer* dacB_buffer = iio_device_create_buffer(dacB, dacBsize, true);

	dacA_GlobalBuffer = dacA_buffer;
	dacB_GlobalBuffer = dacB_buffer;

	int ret;

	if (dmaSync)
	{
		ret = iio_device_attr_write_bool(dacA, "dma_sync", true);
		ret = iio_device_attr_write_bool(dacB, "dma_sync", true);
	}

	short* p_dat;
	int i = 0;

	for (p_dat = (short*)iio_buffer_start(dacA_buffer); (p_dat < iio_buffer_end(dacA_buffer));
		(short*)p_dat++, i++) {
		*p_dat = dacAdata[i];
	}

	i = 0;
	for (p_dat = (short*)iio_buffer_start(dacB_buffer); (p_dat < iio_buffer_end(dacB_buffer));
		(short*)p_dat++, i++) {
		*p_dat = dacBdata[i];
	}

	ret = iio_buffer_push(dacA_buffer);
	ret = iio_buffer_push(dacB_buffer);

	if (dmaSync)
	{
		ret = iio_device_attr_write_bool(dacA, "dma_sync_start", true);
		ret = iio_device_attr_write_bool(dacB, "dma_sync_start", true);

		ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
		ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	}

	return ret;
}

int checkCalibration(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_device* adc_trigger = iio_context_find_device(ctx, "m2k-adc-trigger");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* dacA_ch0 = iio_device_find_channel(dacA, "voltage0", true);
	struct iio_channel* dacB_ch0 = iio_device_find_channel(dacB, "voltage0", true);
	struct iio_channel* ad5625_ch0 = iio_device_find_channel(ad5625, "voltage0", true);
	struct iio_channel* ad5625_ch1 = iio_device_find_channel(ad5625, "voltage1", true);
	struct iio_channel* ad5625_ch2 = iio_device_find_channel(ad5625, "voltage2", true);
	struct iio_channel* ad5625_ch3 = iio_device_find_channel(ad5625, "voltage3", true);
	struct iio_channel* fabric_ch0in = iio_device_find_channel(fabric, "voltage0", false);
	struct iio_channel* fabric_ch1in = iio_device_find_channel(fabric, "voltage1", false);
	struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
	struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);
	struct iio_channel* trig_ch4 = iio_device_find_channel(adc_trigger, "voltage4", false);
	struct iio_channel* trig_ch5 = iio_device_find_channel(adc_trigger, "voltage5", false);
	struct iio_channel* trig_ch6 = iio_device_find_channel(adc_trigger, "voltage6", false);

	double ad5625_ch0_raw, ad5625_ch1_raw, ad5625_ch2_raw, ad5625_ch3_raw;
	double adc_ch0_calibscale, adc_ch1_calibscale;
	double dacA_ch0_calibscale, dacB_ch0_calibscale;
	double fabric_ch0in_gain, fabric_ch1in_gain;
	double fabric_ch0out_powerdown, fabric_ch1out_powerdown;

	int ret;

	char buffer[256];
	ret = iio_device_attr_read(adc, "sampling_frequency", buffer, 256);
	printf("adc sampling frequency: %s\n", buffer);
	ret = iio_device_attr_read(dacA, "sampling_frequency", buffer, 256);
	printf("adc sampling frequency: %s\n", buffer);
	ret = iio_device_attr_read(dacB, "sampling_frequency", buffer, 256);
	printf("adc sampling frequency: %s\n", buffer);

	ret = iio_channel_attr_read(adc_ch0, "calibscale", buffer, 256);
	printf("adc_ch0 calibscale: %s\n", buffer);
	ret = iio_channel_attr_read(adc_ch1, "calibscale", buffer, 256);
	printf("adc_ch1 calibscale: %s\n", buffer);
	ret = iio_device_attr_read(dacA, "calibscale", buffer, 256);
	printf("dacA_ch0 calibscale: %s\n", buffer);
	ret = iio_device_attr_read(dacB, "calibscale", buffer, 256);
	printf("dacB_ch0 calibscale: %s\n", buffer);

	ret = iio_channel_attr_read(ad5625_ch0, "raw", buffer, 256);
	printf("ad5625_ch0 raw: %s\n", buffer);
	ret = iio_channel_attr_read(ad5625_ch1, "raw", buffer, 256);
	printf("ad5625_ch1 raw: %s\n", buffer);
	ret = iio_channel_attr_read(ad5625_ch2, "raw", buffer, 256);
	printf("ad5625_ch2 raw: %s\n", buffer);
	ret = iio_channel_attr_read(ad5625_ch3, "raw", buffer, 256);
	printf("ad5625_ch3 raw: %s\n", buffer);

	ret = iio_channel_attr_read(fabric_ch0in, "gain", buffer, 256);
	printf("fabric_ch0in gain: %s\n", buffer);
	ret = iio_channel_attr_read(fabric_ch1in, "gain", buffer, 256);
	printf("fabric_ch1in gain: %s\n", buffer);
	ret = iio_channel_attr_read(fabric_ch0out, "powerdown", buffer, 256);
	printf("fabric_ch0out powerdown: %s\n", buffer);
	ret = iio_channel_attr_read(fabric_ch1out, "powerdown", buffer, 256);
	printf("fabric_ch1out powerdown: %s\n", buffer);

	ret = iio_device_attr_read(fabric, "calibration_mode", buffer, 256);
	printf("fabric calibration mode: %s\n", buffer);

	ret = iio_channel_attr_read(trig_ch4, "mode", buffer, 256);
	printf("adctrig 4 mode: %s\n", buffer);
	ret = iio_channel_attr_read(trig_ch5, "mode", buffer, 256);
	printf("adctrig 5 mode: %s\n", buffer);
	ret = iio_channel_attr_read(trig_ch6, "logic_mode", buffer, 256);
	printf("adctrig 6 logic mode: %s\n", buffer);

	return ret;
}

void getSamples(struct iio_context* ctx, double adcData[2][1024], double adcSampleRate)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_buffer* adcBuffer = iio_device_create_buffer(adc, 1024, false);

	int ret;

	ret = iio_buffer_refill(adcBuffer);

	char* start = iio_buffer_start(adcBuffer);
	char* end = iio_buffer_end(adcBuffer);
	ptrdiff_t step = iio_buffer_step(adcBuffer);

	int i = 0;
	for (char* p = start; p < end; p += step) {
		int16_t* samples = (int16_t*)p;
		printf("%d,%d\n", samples[0], samples[1]);
		adcData[0][i] = processSample(samples[0], 0, adcSampleRate, true);
		adcData[1][i] = processSample(samples[1], 1, adcSampleRate, true);
		i++;
	}

	iio_buffer_destroy(adcBuffer);
}

int calibrateDACgain(struct iio_context* ctx)
{
	struct iio_device* adc = iio_context_find_device(ctx, "m2k-adc");
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");
	struct iio_device* fabric = iio_context_find_device(ctx, "m2k-fabric");
	struct iio_device* ad5625 = iio_context_find_device(ctx, "ad5625");

	struct iio_channel* adc_ch0 = iio_device_find_channel(adc, "voltage0", false);
	struct iio_channel* adc_ch1 = iio_device_find_channel(adc, "voltage1", false);
	struct iio_channel* dacA_ch0 = iio_device_find_channel(dacA, "voltage0", true);
	struct iio_channel* dacB_ch0 = iio_device_find_channel(dacB, "voltage0", true);
	struct iio_channel* ad5625_ch0 = iio_device_find_channel(ad5625, "voltage0", true);
	struct iio_channel* ad5625_ch1 = iio_device_find_channel(ad5625, "voltage1", true);
	struct iio_channel* fabric_ch0out = iio_device_find_channel(fabric, "voltage0", true);
	struct iio_channel* fabric_ch1out = iio_device_find_channel(fabric, "voltage1", true);

	int ret;

	setCalibrationMode(fabric, DAC);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", true);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", true);

	enableDACchannel(ctx, 0, true);
	enableDACchannel(ctx, 1, true);
	
	int16_t value = processRawSample(1024);

	struct iio_buffer* buffer0_gain = iio_device_create_buffer(dacA, 256, true);
	struct iio_buffer* buffer1_gain = iio_device_create_buffer(dacB, 256, true);

	short* p_dat;
	int i = 0;

	for (p_dat = (short*)iio_buffer_start(buffer0_gain); (p_dat < iio_buffer_end(buffer0_gain));
		(short*)p_dat++, i++) {
		*p_dat = value;
	}

	i = 0;
	for (p_dat = (short*)iio_buffer_start(buffer1_gain); (p_dat < iio_buffer_end(buffer1_gain));
		(short*)p_dat++, i++) {
		*p_dat = value;
	}

	ret = iio_buffer_push(buffer0_gain);
	ret = iio_buffer_push(buffer1_gain);

	ret = iio_device_attr_write_bool(dacA, "dma_sync_start", true);
	ret = iio_device_attr_write_bool(dacB, "dma_sync_start", true);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	ret = iio_device_attr_write_bool(dacA, "dma_sync", false);
	ret = iio_device_attr_write_bool(dacB, "dma_sync", false);

	ret = iio_channel_attr_write_bool(fabric_ch0out, "powerdown", false);
	ret = iio_channel_attr_write_bool(fabric_ch1out, "powerdown", false);

	Sleep(50);

	double (*dacGainData)[NUM_CALIBGAIN_SAMPLES] = malloc(2 * sizeof(*dacGainData));
	if (dacGainData == NULL) {
		fprintf(stderr, "Memory allocation failed\n");
		return -1;
	}

	enableADCchannel(ctx, 0, true);
	enableADCchannel(ctx, 1, true);

	struct iio_buffer* gainBuffer = iio_device_create_buffer(adc, NUM_CALIBGAIN_SAMPLES, false);
	ret = iio_buffer_refill(gainBuffer);

	char* start = iio_buffer_start(gainBuffer);
	char* end = iio_buffer_end(gainBuffer);
	ptrdiff_t step = iio_buffer_step(gainBuffer);

	i = 0;
	for (char* p = start; p < end; p += step) {
		int16_t* samples = (int16_t*)p;

		dacGainData[0][i] = processSample(samples[0], 0, 1e8, false);
		dacGainData[1][i] = processSample(samples[1], 1, 1e8, false);
		i++;
	}

	enableADCchannel(ctx, 0, false);
	enableADCchannel(ctx, 1, false);

	iio_buffer_destroy(gainBuffer);
	iio_buffer_destroy(buffer0_gain);
	iio_buffer_destroy(buffer1_gain);

	int16_t ch0_avg = average(dacGainData[0], NUM_CALIBGAIN_SAMPLES);
	int16_t ch1_avg = average(dacGainData[1], NUM_CALIBGAIN_SAMPLES);

	free(dacGainData);

	int16_t temp = ch0_avg;
	convertChannelHostFormat(adc_ch0, &ch0_avg, &temp);
	temp = ch1_avg;
	convertChannelHostFormat(adc_ch0, &ch1_avg, &temp);

	float voltage0 = convRawToVolts(ch0_avg, m_adc_calib_gain[0], 1, 1, 0);
	float voltage1 = convRawToVolts(ch1_avg, m_adc_calib_gain[1], 1, 1, 0);

	voltage0 *= 9.06;
	voltage1 *= 9.06;

	m_dac_a_ch_vlsb = voltage0 / 1024;
	m_dac_b_ch_vlsb = voltage1 / 1024;

	//ret = iio_channel_attr_write_bool(fabricChn0, "powerdown", true);
	//ret = iio_channel_attr_write_bool(fabricChn1, "powerdown", true);

	//ret = iio_device_attr_write_bool(dac0, "dma_sync", true);
	//ret = iio_device_attr_write_bool(dac1, "dma_sync", true);

	//double m_dac_default_vlsb = 10.0 / ((double)(1 << 12));

	//ret = iio_device_attr_write_longlong(dacA, "calibscale", m_dac_default_vlsb / m_dac_a_ch_vlsb);
	//ret = iio_device_attr_write_longlong(dacB, "calibscale", m_dac_default_vlsb / m_dac_b_ch_vlsb);
	dacStop(ctx);
	enableDACchannel(ctx, 0, false);
	enableDACchannel(ctx, 1, false);

	setCalibrationMode(fabric, NONE);

	return ret;
}

int restoreDacFromCalibMode(struct iio_context* ctx)
{
	struct iio_device* dacA = iio_context_find_device(ctx, "m2k-dac-a");
	struct iio_device* dacB = iio_context_find_device(ctx, "m2k-dac-b");

	int ret;

	ret = iio_device_set_kernel_buffers_count(dacA, 4);
	ret = iio_device_set_kernel_buffers_count(dacB, 4);

	ret = configDacSamplerate(ctx);

	ret = enableDACchannel(ctx, 0, false);
	ret = enableDACchannel(ctx, 1, false);

	return ret;
}

int calibrateDAC(struct iio_context* ctx)
{
	int ret;

	ret = setDacInCalibMode(ctx);
	ret = setAdcInCalibMode(ctx);

	ret = configAdcSamplerate(ctx);
	ret = configDacSamplerate(ctx);

	ret = calibrateDACoffset(ctx);
	ret = calibrateDACgain(ctx);

	ret = updateDacCorrections(ctx);

	ret = restoreAdcFromCalibMode(ctx);
	ret = restoreDacFromCalibMode(ctx);

	return ret;
}

int calibrateAll(struct iio_context* ctx)
{
	int ret;

	ret = calibrateADC(ctx);
	if (!m_adc_calibrated) return -1;

	ret = calibrateDAC(ctx);
	return 0;
}