
// type for the R,G,B histograms for each tree
typedef struct {
    uint8_t R[256]; // 256 values between 0 and 255 for the red pixels histogram
    uint8_t G[256]; // 256 values between 0 and 255 for the green pixels histogram
    uint8_t B[256]; // 256 values between 0 and 255 for the blue pixels histogram
} histogram_t;

// type for all the data to send via LoRa
typedef struct {
    float temperature;
    float humidity;
    float battery;
    uint16_t luminosity;
    uint8_t n_Histogram; // number of histograms (one per tree)
    histogram_t** histograms; // histograms array
} camera_forest_data_t;

histogram_t histogram_1, histogram_2, histogram_3;

histogram_t* histogram_set_1[5]  = {&histogram_1, &histogram_3, &histogram_1, &histogram_1, &histogram_3};
histogram_t* histogram_set_2[10] = {&histogram_1, &histogram_2, &histogram_3, &histogram_1, &histogram_2, &histogram_3, &histogram_1, &histogram_2, &histogram_3, &histogram_1};
histogram_t* histogram_set_3[15] = {&histogram_2, &histogram_3, &histogram_2, &histogram_3, &histogram_2, &histogram_3, &histogram_2, &histogram_3, &histogram_2, &histogram_3, &histogram_2, &histogram_3, &histogram_2, &histogram_3, &histogram_2};

camera_forest_data_t data_set_1 = 
{
    .temperature = 30.5f,
    .humidity = 84.3f,
    .battery = 47.3f,
    .luminosity = 1874,
    .n_Histogram = 5,
    .histograms = histogram_set_1
};

camera_forest_data_t data_set_2 = 
{
    .temperature = 30.5f,
    .humidity = 84.3f,
    .battery = 47.3f,
    .luminosity = 1874,
    .n_Histogram = 10,
    .histograms = histogram_set_2
};

camera_forest_data_t data_set_3 = 
{
    .temperature = 30.5f,
    .humidity = 84.3f,
    .battery = 47.3f,
    .luminosity = 1874,
    .n_Histogram = 15,
    .histograms = histogram_set_3
};

void init_test_data()
{
    // create arbitrary histogram
	for(uint8_t i = 0; i < 255; i++)
	{
		histogram_1.R[i] = i;
		histogram_1.G[i] = 255 - i;
		histogram_1.B[i] = 128;

		histogram_2.R[i] = 255 - i;
		histogram_2.G[i] = 128;
		histogram_2.B[i] = i;

		histogram_3.R[i] = 128;
		histogram_3.G[i] = i;
		histogram_3.B[i] = 255 - i;
	}
}