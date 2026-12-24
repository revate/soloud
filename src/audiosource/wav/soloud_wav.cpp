/*
SoLoud audio engine
Copyright (c) 2013-2018 Jari Komppa

This software is provided 'as-is', without any express or implied
warranty. In no event will the authors be held liable for any damages
arising from the use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

   1. The origin of this software must not be misrepresented; you must not
   claim that you wrote the original software. If you use this software
   in a product, an acknowledgment in the product documentation would be
   appreciated but is not required.

   2. Altered source versions must be plainly marked as such, and must not be
   misrepresented as being the original software.

   3. This notice may not be removed or altered from any source
   distribution.
*/

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "soloud.h"
#include "soloud_wav.h"
#include "soloud_file.h"
#include "stb_vorbis.h"
#include "dr_mp3.h"
#include "dr_wav.h"
#include "dr_flac.h"

// REVATE (ogg/opus audit 2026-11-20): a decoder that hands back fewer frames than the header claimed
// (cut or corrupt file) used to leave the tail of mData uninitialised: the engine played heap bytes
// and the upload converter encoded them into the published Opus. Keep only what was decoded: pack the
// planar channels down to the new stride and shrink mSampleCount.
static void shrinkPlanar(float* aData, unsigned int aChannels, unsigned int aOld, unsigned int aNew)
{
	unsigned int k;
	for (k = 1; k < aChannels; k++)
		memmove(aData + k * aNew, aData + k * aOld, sizeof(float) * aNew);
}

namespace SoLoud
{
	WavInstance::WavInstance(Wav *aParent)
	{
		mParent = aParent;
		mOffset = 0;
	}

	unsigned int WavInstance::getAudio(float *aBuffer, unsigned int aSamplesToRead, unsigned int aBufferSize)
	{		
		if (mParent->mData == NULL)
			return 0;

		unsigned int dataleft = mParent->mSampleCount - mOffset;
		unsigned int copylen = dataleft;
		if (copylen > aSamplesToRead)
			copylen = aSamplesToRead;

		unsigned int i;
		for (i = 0; i < mChannels; i++)
		{
			memcpy(aBuffer + i * aBufferSize, mParent->mData + mOffset + i * mParent->mSampleCount, sizeof(float) * copylen);
		}

		mOffset += copylen;
		return copylen;
	}

	result WavInstance::rewind()
	{
		mOffset = 0;
		mStreamPosition = 0.0f;
		return 0;
	}

	bool WavInstance::hasEnded()
	{
		if (!(mFlags & AudioSourceInstance::LOOPING) && mOffset >= mParent->mSampleCount)
		{
			return 1;
		}
		return 0;
	}

	Wav::Wav()
	{
		mData = NULL;
		mSampleCount = 0;
	}
	
	Wav::~Wav()
	{
		stop();
		delete[] mData;
	}

#define MAKEDWORD(a,b,c,d) (((d) << 24) | ((c) << 16) | ((b) << 8) | (a))

	result Wav::loadwav(MemoryFile *aReader)
	{
		drwav decoder;

		if (!drwav_init_memory(&decoder, aReader->getMemPtr(), aReader->length(),NULL))
		{
			return FILE_LOAD_FAILED;
		}

		drwav_uint64 samples = decoder.totalPCMFrameCount;

		if (!samples)
		{
			drwav_uninit(&decoder);
			return FILE_LOAD_FAILED;
		}

		// REVATE (fuzz BUG-4): the per-block `tmp[512 * MAX_CHANNELS]` stack
		// buffer below is indexed by decoder.channels, and
		// drwav_read_pcm_frames_f32 writes blockSize*channels floats into it —
		// a WAV declaring more channels than MAX_CHANNELS overflows the stack
		// (stack-buffer-overflow). Reject out-of-range channel counts up front.
		if (decoder.channels == 0 || decoder.channels > MAX_CHANNELS)
		{
			drwav_uninit(&decoder);
			return FILE_LOAD_FAILED;
		}

		// REVATE (fuzz NOTE-C): cap the decoded-sample allocation. A malformed
		// header can declare a huge frame count -> multi-GB `new float[]` (OOM),
		// and the (unsigned int) cast below can truncate -> short/inconsistent
		// buffer. Bound total floats to ~1 GB (256M * 4 bytes).
		// revate: and a WAV cannot hold more samples than its bytes do: every dr_wav format
		// takes at least 4 bits per sample (IMA/MS ADPCM; PCM, float, a-law, u-law 8+), so a
		// data/fact chunk claiming more than 2 per file byte is a lie. A 173-byte file asked
		// for 778 MB and an 828-byte one for 1 GB under the cap above (sound fuzz oom, 2026-10-28).
		if ((drwav_uint64)samples * decoder.channels > 256ull * 1024 * 1024 ||
			(drwav_uint64)samples * decoder.channels > 2ull * aReader->length() + 4096)
		{
			drwav_uninit(&decoder);
			return FILE_LOAD_FAILED;
		}

		mData = new float[(unsigned int)(samples * decoder.channels)];
		mBaseSamplerate = (float)decoder.sampleRate;
		mSampleCount = (unsigned int)samples;
		mChannels = decoder.channels;

		unsigned int i, j, k;
		for (i = 0; i < mSampleCount; i += 512)
		{
			float tmp[512 * MAX_CHANNELS];
			unsigned int blockSize = (mSampleCount - i) > 512 ? 512 : mSampleCount - i;
			unsigned int got = (unsigned int)drwav_read_pcm_frames_f32(&decoder, blockSize, tmp);
			for (j = 0; j < got; j++)
			{
				for (k = 0; k < decoder.channels; k++)
				{
					mData[k * mSampleCount + i + j] = tmp[j * decoder.channels + k];
				}
			}
			if (got < blockSize)
			{
				shrinkPlanar(mData, decoder.channels, mSampleCount, i + got);
				mSampleCount = i + got;
				break;
			}
		}
		drwav_uninit(&decoder);

		return SO_NO_ERROR;
	}

	result Wav::loadogg(MemoryFile *aReader)
	{	
		int e = 0;
		stb_vorbis *vorbis = 0;
		vorbis = stb_vorbis_open_memory(aReader->getMemPtr(), aReader->length(), &e, 0);

		if (0 == vorbis)
		{
			return FILE_LOAD_FAILED;
		}

        stb_vorbis_info info = stb_vorbis_get_info(vorbis);
		mBaseSamplerate = (float)info.sample_rate;
        int samples = stb_vorbis_stream_length_in_samples(vorbis);

		if (info.channels > MAX_CHANNELS)
		{
			mChannels = MAX_CHANNELS;
		}
		else
		{
			mChannels = info.channels;
		}
		// REVATE (fuzz NOTE-C): reject non-positive / oversized sample counts
		// before the allocation (bound total floats to ~1 GB).
		// REVATE (ogg audit 2026-11-19): the sample count is the file's CLAIMED last granule;
		// refuse a claim above 1024 samples per file byte (even silence-only Vorbis packs far
		// looser), so a 200-byte file cannot ask for a 1 GB buffer.
		if (samples <= 0 || (long long)samples * mChannels > 256ll * 1024 * 1024
			|| (long long)samples > 1024ll * aReader->length())
		{
			stb_vorbis_close(vorbis);
			return FILE_LOAD_FAILED;
		}
		mData = new float[samples * mChannels];
		memset(mData, 0, samples * mChannels * sizeof(float));
		mSampleCount = samples;
		samples = 0;
		while(1)
		{
			float **outputs;
            int n = stb_vorbis_get_frame_float(vorbis, NULL, &outputs);
			// REVATE (ogg audit 2026-11-19): the decoded stream may be longer than the claimed
			// granule sized mData; never copy past mSampleCount (heap overflow with hostile files).
			if (n > (int)(mSampleCount - samples))
				n = (int)(mSampleCount - samples);
			if (n <= 0)
            {
				break;
            }

			unsigned int ch;
			for (ch = 0; ch < mChannels; ch++)
				memcpy(mData + samples + mSampleCount * ch, outputs[ch], sizeof(float) * n);

			samples += n;
		}
        stb_vorbis_close(vorbis);

		return 0;
	}

	result Wav::loadmp3(MemoryFile *aReader)
	{
		drmp3 decoder;

		if (!drmp3_init_memory(&decoder, aReader->getMemPtr(), aReader->length(), NULL))
		{
			return FILE_LOAD_FAILED;
		}

		drmp3_uint64 samples = drmp3_get_pcm_frame_count(&decoder);

		if (!samples)
		{
			drmp3_uninit(&decoder);
			return FILE_LOAD_FAILED;
		}

		// REVATE (fuzz NOTE-C): cap decoded-sample allocation (~1 GB bound).
		if ((drmp3_uint64)samples * decoder.channels > 256ull * 1024 * 1024)
		{
			drmp3_uninit(&decoder);
			return FILE_LOAD_FAILED;
		}
		mData = new float[(unsigned int)(samples * decoder.channels)];
		mBaseSamplerate = (float)decoder.sampleRate;
		mSampleCount = (unsigned int)samples;
		mChannels = decoder.channels;
		drmp3_seek_to_pcm_frame(&decoder, 0);

		unsigned int i, j, k;
		for (i = 0; i<mSampleCount; i += 512)
		{
			float tmp[512 * MAX_CHANNELS];
			unsigned int blockSize = (mSampleCount - i) > 512 ? 512 : mSampleCount - i;
			unsigned int got = (unsigned int)drmp3_read_pcm_frames_f32(&decoder, blockSize, tmp);
			for (j = 0; j < got; j++) 
			{
				for (k = 0; k < decoder.channels; k++) 
				{
					mData[k * mSampleCount + i + j] = tmp[j * decoder.channels + k];
				}
			}
			if (got < blockSize)
			{
				shrinkPlanar(mData, decoder.channels, mSampleCount, i + got);
				mSampleCount = i + got;
				break;
			}
		}
		drmp3_uninit(&decoder);

		return SO_NO_ERROR;
	}

	result Wav::loadflac(MemoryFile *aReader)
	{
		drflac *decoder = drflac_open_memory(aReader->mDataPtr, aReader->mDataLength, NULL);

		if (!decoder)
		{
			return FILE_LOAD_FAILED;
		}

		drflac_uint64 samples = decoder->totalPCMFrameCount;

		if (!samples)
		{
			drflac_close(decoder);
			return FILE_LOAD_FAILED;
		}

		// REVATE (fuzz NOTE-C): cap decoded-sample allocation (~1 GB bound).
		// REVATE (audit CLI3-1, 2026-12-24): the frame count is the STREAMINFO claim. A FLAC frame
		// holds at most 65535 samples and takes 12 bytes or more (header, one constant subframe,
		// CRC), so no real file has more than ~5500 frames per byte; refuse a claim above 8192 per
		// file byte, so a 100-byte file cannot ask for a 1 GB buffer (loadwav / loadogg do the same).
		if ((drflac_uint64)samples * decoder->channels > 256ull * 1024 * 1024
			|| samples > 8192ull * aReader->length())
		{
			drflac_close(decoder);
			return FILE_LOAD_FAILED;
		}
		mData = new float[(unsigned int)(samples * decoder->channels)];
		mBaseSamplerate = (float)decoder->sampleRate;
		mSampleCount = (unsigned int)samples;
		mChannels = decoder->channels;
		drflac_seek_to_pcm_frame(decoder, 0);

		unsigned int i, j, k;
		for (i = 0; i < mSampleCount; i += 512)
		{
			float tmp[512 * MAX_CHANNELS];
			unsigned int blockSize = (mSampleCount - i) > 512 ? 512 : mSampleCount - i;
			unsigned int got = (unsigned int)drflac_read_pcm_frames_f32(decoder, blockSize, tmp);
			for (j = 0; j < got; j++)
			{
				for (k = 0; k < decoder->channels; k++)
				{
					mData[k * mSampleCount + i + j] = tmp[j * decoder->channels + k];
				}
			}
			if (got < blockSize)
			{
				shrinkPlanar(mData, decoder->channels, mSampleCount, i + got);
				mSampleCount = i + got;
				break;
			}
		}
		drflac_close(decoder);

		return SO_NO_ERROR;
	}

    result Wav::testAndLoadFile(MemoryFile *aReader)
    {
		delete[] mData;
		mData = 0;
		mSampleCount = 0;
		mChannels = 1;
        int tag = aReader->read32();
		result res = FILE_LOAD_FAILED;
		if (tag == MAKEDWORD('O','g','g','S'))
        {
			res = loadogg(aReader);

		}
        else if (tag == MAKEDWORD('R','I','F','F'))
        {
			res = loadwav(aReader);
		}
		else if (tag == MAKEDWORD('f', 'L', 'a', 'C'))
		{
			res = loadflac(aReader);
		}
		else if (loadmp3(aReader) == SO_NO_ERROR)
		{
			res = SO_NO_ERROR;
		}
		// REVATE (fuzz 2026-11-19): every header's sample rate is a 32-bit field the mixer resamples
		// FROM, at a cost linear in it (a 32 MHz Vorbis claim = 1.5 M source samples per 2048-sample
		// block, 10 s timeout). No real format is above 384 kHz; refuse the rest at load for all codecs.
		if (res == SO_NO_ERROR && (mBaseSamplerate < 1.0f || mBaseSamplerate > 384000.0f))
		{
			delete[] mData;
			mData = 0;
			mSampleCount = 0;
			return FILE_LOAD_FAILED;
		}
		return res;
    }

	result Wav::load(const char *aFilename)
	{
		if (aFilename == 0)
			return INVALID_PARAMETER;
		stop();
		DiskFile dr;
		int res = dr.open(aFilename);
		if (res == SO_NO_ERROR)
			return loadFile(&dr);
		return res;
	}

	result Wav::loadMem(const unsigned char *aMem, unsigned int aLength, bool aCopy, bool aTakeOwnership)
	{
		if (aMem == NULL || aLength == 0)
			return INVALID_PARAMETER;
		stop();

		MemoryFile dr;
        dr.openMem(aMem, aLength, aCopy, aTakeOwnership);
		return testAndLoadFile(&dr);
	}

	result Wav::loadFile(File *aFile)
	{
		if (!aFile)
			return INVALID_PARAMETER;
		stop();

		MemoryFile mr;
		result res = mr.openFileToMem(aFile);

		if (res != SO_NO_ERROR)
		{
			return res;
		}
		return testAndLoadFile(&mr);
	}

	AudioSourceInstance *Wav::createInstance()
	{
		return new WavInstance(this);
	}

	double Wav::getLength()
	{
		if (mBaseSamplerate == 0)
			return 0;
		return mSampleCount / mBaseSamplerate;
	}

	result Wav::loadRawWave8(unsigned char *aMem, unsigned int aLength, float aSamplerate, unsigned int aChannels)
	{
		if (aMem == 0 || aLength == 0 || aSamplerate <= 0 || aChannels < 1)
			return INVALID_PARAMETER;
		stop();
		delete[] mData;
		mData = new float[aLength];	
		mSampleCount = aLength / aChannels;
		mChannels = aChannels;
		mBaseSamplerate = aSamplerate;
		unsigned int i;
		for (i = 0; i < aLength; i++)
			mData[i] = ((signed)aMem[i] - 128) / (float)0x80;
		return SO_NO_ERROR;
	}

	result Wav::loadRawWave16(short *aMem, unsigned int aLength, float aSamplerate, unsigned int aChannels)
	{
		if (aMem == 0 || aLength == 0 || aSamplerate <= 0 || aChannels < 1)
			return INVALID_PARAMETER;
		stop();
		delete[] mData;
		mData = new float[aLength];
		mSampleCount = aLength / aChannels;
		mChannels = aChannels;
		mBaseSamplerate = aSamplerate;
		unsigned int i;
		for (i = 0; i < aLength; i++)
			mData[i] = ((signed short)aMem[i]) / (float)0x8000;
		return SO_NO_ERROR;
	}

	result Wav::loadRawWave(float *aMem, unsigned int aLength, float aSamplerate, unsigned int aChannels, bool aCopy, bool aTakeOwndership)
	{
		if (aMem == 0 || aLength == 0 || aSamplerate <= 0 || aChannels < 1)
			return INVALID_PARAMETER;
		stop();
		delete[] mData;
		if (aCopy == true || aTakeOwndership == false)
		{
			mData = new float[aLength];
			memcpy(mData, aMem, sizeof(float) * aLength);
		}
		else
		{
			mData = aMem;
		}
		mSampleCount = aLength / aChannels;
		mChannels = aChannels;
		mBaseSamplerate = aSamplerate;
		return SO_NO_ERROR;
	}
};
