// ==================================| Third Party Node Template |==================================

#pragma once
#include <JuceHeader.h>
#include <vector>
#include <algorithm>
#include <cmath>

namespace project
{
using namespace juce;
using namespace hise;
using namespace scriptnode;

// ==========================| The node class with all required callbacks |==========================

template <int NV> struct dottoreverb: public data::base
{
    struct DelayLine
    {
        std::vector<float> buffer;
        int writeIndex = 0;

        void prepare(int maxDelaySamples)
        {
            buffer.assign(maxDelaySamples + 1, 0.0f);
            writeIndex = 0;
        }

        void reset()
        {
            std::fill(buffer.begin(), buffer.end(), 0.0f);
            writeIndex = 0;
        }

        float read(int delaySamples) const
        {
            if (buffer.empty() || delaySamples < 0 || delaySamples >= (int)buffer.size())
    return 0.0f;

            int readIndex = writeIndex - delaySamples;

            if (readIndex < 0)
                readIndex += (int)buffer.size();

            return buffer[readIndex];
        }

        void write(float input)
        {
            if (buffer.empty())
                return;

            buffer[writeIndex] = input;

            writeIndex++;

            if (writeIndex >= (int)buffer.size())
                writeIndex = 0;
        }
    };
    float processAllPass(DelayLine& delay, float input, int delaySamples, float coefficient)
{
    const float delayed = delay.read(delaySamples);

    const float state = input - coefficient * delayed;

    delay.write(state);

    return delayed + coefficient * state;
}

float processDelay(DelayLine& delay, float input, int delaySamples)
{
    const float delayed = delay.read(delaySamples);

    delay.write(input);

    return delayed;
}

float processDamping(float input, int channel)
{
    const float dampingAmount = static_cast<float>(damping);

    dampingState[channel] =
        (1.0f - dampingAmount) * input
        + dampingAmount * dampingState[channel];

    return dampingState[channel];
}
// Input Diffusion Coefficients
double inputDiffusion1 = 0.75;
double inputDiffusion2 = 0.625;
// Tank Diffusion Coefficients
double decayDiffusion1 = -0.70;
double decayDiffusion2 = 0.50;

// Damping Filter States
float dampingState[2] = { 0.0f, 0.0f };
float processInputDiffusion(float input)
{
    const double scale = (sampleRate / 29761.0) * size;

    input = processAllPass(
        inputDiffusers[0], input,
        static_cast<int>(142.0 * scale),
        static_cast<float>(inputDiffusion1));

    input = processAllPass(
        inputDiffusers[1], input,
        static_cast<int>(107.0 * scale),
        static_cast<float>(inputDiffusion1));

    input = processAllPass(
        inputDiffusers[2], input,
        static_cast<int>(379.0 * scale),
        static_cast<float>(inputDiffusion2));

    input = processAllPass(
        inputDiffusers[3], input,
        static_cast<int>(277.0 * scale),
        static_cast<float>(inputDiffusion2));

    return input;
}


float calculateDecayGain()
{
    const double scale = (sampleRate / 29761.0) * size;

    const double loopSamples =
        static_cast<int>(672.0 * scale) +
        static_cast<int>(4453.0 * scale) +
        static_cast<int>(1800.0 * scale) +
        static_cast<int>(3720.0 * scale) +
        static_cast<int>(908.0 * scale) +
        static_cast<int>(4217.0 * scale) +
        static_cast<int>(2656.0 * scale) +
        static_cast<int>(3163.0 * scale);

    const double loopSeconds = loopSamples / sampleRate;

    const double rt60 = decay < 0.1 ? 0.1 : decay;

    const double gain = std::pow(
        10.0,
        (-3.0 * loopSeconds) / (4.0 * rt60)
    );

    return static_cast<float>(gain);
}


void processTank(float diffusedInput, float decayGain)
{
    const double scale = (sampleRate / 29761.0) * size;

    const int d672  = static_cast<int>(672.0 * scale);
    const int d4453 = static_cast<int>(4453.0 * scale);
    const int d1800 = static_cast<int>(1800.0 * scale);
    const int d3720 = static_cast<int>(3720.0 * scale);

    const int d908  = static_cast<int>(908.0 * scale);
    const int d4217 = static_cast<int>(4217.0 * scale);
    const int d2656 = static_cast<int>(2656.0 * scale);
    const int d3163 = static_cast<int>(3163.0 * scale);

    // Cross-feedback inputs
    tankInput[0] = diffusedInput
    + decayGain * tankDelays[7].read(d3163);

tankInput[1] = diffusedInput
    + decayGain * tankDelays[3].read(d3720);

    // Left tank
    float leftSignal = processAllPass(
        tankDelays[0], tankInput[0], d672,
static_cast<float>(decayDiffusion1));

    leftSignal = processDelay(
        tankDelays[1], leftSignal, d4453);

    leftSignal = processDamping(leftSignal, 0);

    leftSignal *= decayGain;

    leftSignal = processAllPass(
    tankDelays[2], leftSignal, d1800,
    static_cast<float>(decayDiffusion2));

    tankOutput[0] = processDelay(
    tankDelays[3], leftSignal, d3720);

    // Right tank
    float rightSignal = processAllPass(
    tankDelays[4], tankInput[1], d908,
    static_cast<float>(decayDiffusion1));

    rightSignal = processDelay(
        tankDelays[5], rightSignal, d4217);

    rightSignal = processDamping(rightSignal, 1);

    rightSignal *= decayGain;

    rightSignal = processAllPass(
    tankDelays[6], rightSignal, d2656,
    static_cast<float>(decayDiffusion2));

    tankOutput[1] = processDelay(
    tankDelays[7], rightSignal, d3163);
}

void processOutputTaps(float& leftOut, float& rightOut)
{
    const double scale = (sampleRate / 29761.0) * size;

    // Left output taps
    leftOut =
        tankDelays[5].read(static_cast<int>(266.0 * scale))
        + tankDelays[5].read(static_cast<int>(2974.0 * scale))
        - tankDelays[6].read(static_cast<int>(1913.0 * scale))
        + tankDelays[7].read(static_cast<int>(1996.0 * scale))
        - tankDelays[1].read(static_cast<int>(1990.0 * scale))
        - tankDelays[2].read(static_cast<int>(187.0 * scale))
        + tankDelays[3].read(static_cast<int>(1066.0 * scale));

    // Right output taps
    rightOut =
        tankDelays[1].read(static_cast<int>(353.0 * scale))
        + tankDelays[1].read(static_cast<int>(3627.0 * scale))
        - tankDelays[2].read(static_cast<int>(1228.0 * scale))
        + tankDelays[3].read(static_cast<int>(2673.0 * scale))
        - tankDelays[5].read(static_cast<int>(211.0 * scale))
        - tankDelays[6].read(static_cast<int>(335.0 * scale))
        + tankDelays[7].read(static_cast<int>(121.0 * scale));

    leftOut *= 0.6f;
    rightOut *= 0.6f;
}



	// Metadata Definitions ------------------------------------------------------------------------
	
	SNEX_NODE(dottoreverb);
	
	struct MetadataClass
	{
		SN_NODE_ID("dottoreverb");
	};
	
	// set to true if you want this node to have a modulation dragger
	static constexpr bool isModNode() { return false; };
	static constexpr bool isPolyphonic() { return NV > 1; };
	// set to true if your node produces a tail
	static constexpr bool hasTail() { return true; };
	// set to true if your doesn't generate sound from silence and can be suspended when the input signal is silent
	static constexpr bool isSuspendedOnSilence() { return false; };
	// Undefine this method if you want a dynamic channel count
	static constexpr int getFixChannelAmount() { return 2; };
	
	// Define the amount and types of external data slots you want to use
	static constexpr int NumTables = 0;
	static constexpr int NumSliderPacks = 0;
	static constexpr int NumAudioFiles = 0;
	static constexpr int NumFilters = 0;
	static constexpr int NumDisplayBuffers = 0;
	
	// Scriptnode Callbacks ------------------------------------------------------------------------
	
	void prepare(PrepareSpecs specs)
{
    sampleRate = specs.sampleRate;

    inputDiffusers[0].prepare(static_cast<int>(142.0 * sampleRate / 29761.0 * 2.0) + 2);
    inputDiffusers[1].prepare(static_cast<int>(107.0 * sampleRate / 29761.0 * 2.0) + 2);
    inputDiffusers[2].prepare(static_cast<int>(379.0 * sampleRate / 29761.0 * 2.0) + 2);
    inputDiffusers[3].prepare(static_cast<int>(277.0 * sampleRate / 29761.0 * 2.0) + 2);

    tankDelays[0].prepare(static_cast<int>(672.0 * sampleRate / 29761.0 * 2.0) + 2);
    tankDelays[1].prepare(static_cast<int>(4453.0 * sampleRate / 29761.0 * 2.0) + 2);
    tankDelays[2].prepare(static_cast<int>(1800.0 * sampleRate / 29761.0 * 2.0) + 2);
    tankDelays[3].prepare(static_cast<int>(3720.0 * sampleRate / 29761.0 * 2.0) + 2);

    tankDelays[4].prepare(static_cast<int>(908.0 * sampleRate / 29761.0 * 2.0) + 2);
    tankDelays[5].prepare(static_cast<int>(4217.0 * sampleRate / 29761.0 * 2.0) + 2);
    tankDelays[6].prepare(static_cast<int>(2656.0 * sampleRate / 29761.0 * 2.0) + 2);
    tankDelays[7].prepare(static_cast<int>(3163.0 * sampleRate / 29761.0 * 2.0) + 2);
}
	
	void reset()
{
    for (auto& delay : inputDiffusers)
        delay.reset();

    for (auto& delay : tankDelays)
        delay.reset();

    dampingState[0] = 0.0f;
    dampingState[1] = 0.0f;
}
	
	void handleHiseEvent(HiseEvent& e)
	{
		
	}
	
	template <typename T> void process(T& data)
	{
		
		static constexpr int NumChannels = getFixChannelAmount();
		// Cast the dynamic channel data to a fixed channel amount
		auto& fixData = data.template as<ProcessData<NumChannels>>();
		
		// Create a FrameProcessor object
		auto fd = fixData.toFrameData();
		
		const float decayGain = calculateDecayGain();

while(fd.next())
{
    processFrame(fd.toSpan(), decayGain);
}
		
	}
	
	template <typename T> void processFrame(T& data, float decayGain)
{
    auto& left = data[0];
    auto& right = data[1];

    const float input = (left + right) * 0.5f;

    const float diffusedInput = processInputDiffusion(input);

    processTank(diffusedInput, decayGain);

    float wetLeft = 0.0f;
    float wetRight = 0.0f;

    processOutputTaps(wetLeft, wetRight);

    // Stereo Width
    const float mid = (wetLeft + wetRight) * 0.5f;
    const float side = (wetLeft - wetRight) * 0.5f;

    const float widthValue = static_cast<float>(width);

    left = mid + side * widthValue;
    right = mid - side * widthValue;
}

template <typename T> void processFrame(T& data)
{
    const float decayGain = calculateDecayGain();

    processFrame(data, decayGain);
}
	
	int handleModulation(double& value)
	{
		
		return 0;
		
	}
	
	void setExternalData(const ExternalData& data, int index)
	{
		
	}
	// Dattorro Reverb Parameters
	double decay = 4.0;
	double damping = 0.0005;
	double size = 1.0;
	double width = 1.0;
	double sampleRate = 44100.0;

	DelayLine inputDiffusers[4];
	DelayLine tankDelays[8];
	float tankInput[2] = { 0.0f, 0.0f };
	float tankOutput[2] = { 0.0f, 0.0f };
	// Parameter Functions -------------------------------------------------------------------------
	
	template <int P> void setParameter(double v)
{
    if (P == 0)
        decay = v;

    else if (P == 1)
        damping = v;

    else if (P == 2)
        size = v;

    else if (P == 3)
        width = v;
}
	
	void createParameters(ParameterDataList& data)
{
    {
        parameter::data p("Decay", { 0.1, 20.0 });
        registerCallback<0>(p);
        p.setDefaultValue(4.0);
        data.add(std::move(p));
    }

    {
    parameter::data p("Damping", { 0.0, 0.9999999 });
    registerCallback<1>(p);
    p.setDefaultValue(0.0005);
    data.add(std::move(p));
}

    {
        parameter::data p("Size", { 0.5, 2.0 });
        registerCallback<2>(p);
        p.setDefaultValue(1.0);
        data.add(std::move(p));
    }

    {
        parameter::data p("Width", { 0.0, 1.0 });
        registerCallback<3>(p);
        p.setDefaultValue(1.0);
        data.add(std::move(p));
    }
}
};
}


