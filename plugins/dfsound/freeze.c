/***************************************************************************
                          freeze.c  -  description
                             -------------------
    begin                : Wed May 15 2002
    copyright            : (C) 2002 by Pete Bernert
    email                : BlackDove@addcom.de
 ***************************************************************************/
/***************************************************************************
 *                                                                         *
 *   This program is free software; you can redistribute it and/or modify  *
 *   it under the terms of the GNU General Public License as published by  *
 *   the Free Software Foundation; either version 2 of the License, or     *
 *   (at your option) any later version. See also the license.txt file for *
 *   additional informations.                                              *
 *                                                                         *
 ***************************************************************************/

#include <stddef.h>
#include <assert.h>
#include "stdafx.h"

#define _IN_FREEZE

#include "externals.h"
#include "registers.h"
#include "spu.h"
#include "psemu_plugin_defs.h"

////////////////////////////////////////////////////////////////////////
// freeze structs
////////////////////////////////////////////////////////////////////////

typedef struct
{
 int            AttackModeExp;
 int            AttackTime;
 int            DecayTime;
 int            SustainLevel;
 int            SustainModeExp;
 int            SustainModeDec;
 int            SustainTime;
 int            ReleaseModeExp;
 unsigned int   ReleaseVal;
 int            ReleaseTime;
 int            ReleaseStartTime; 
 int            ReleaseVol; 
 int            lTime;
 int            lVolume;
} ADSRInfo;

typedef struct
{
 int            State;
 int            AttackModeExp;
 int            AttackRate;
 int            DecayRate;
 int            SustainLevel;
 int            SustainModeExp;
 int            SustainIncrease;
 int            SustainRate;
 int            ReleaseModeExp;
 int            ReleaseRate;
 int            EnvelopeVol;
 int            lVolume;
 int            StepCounter;
 int            lDummy2;
} ADSRInfoEx_orig;

typedef struct
{
 // no mutexes used anymore... don't need them to sync access
 //HANDLE            hMutex;

 int               bNew;                               // start flag

 int               iSBPos;                             // mixing stuff
 int               spos;
 int               sinc;
 int               SB[32+32];                          // Pete added another 32 dwords in 1.6 ... prevents overflow issues with gaussian/cubic interpolation (thanx xodnizel!), and can be used for even better interpolations, eh? :)
 int               sval;

 int               iStart;                             // start ptr into sound mem
 int               iCurr;                              // current pos in sound mem
 int               iLoop;                              // loop ptr in sound mem

 int               bOn;                                // is channel active (sample playing?)
 int               bStop;                              // is channel stopped (sample _can_ still be playing, ADSR Release phase)
 int               bReverb;                            // can we do reverb on this channel? must have ctrl register bit, to get active
 int               iActFreq;                           // current psx pitch
 int               iUsedFreq;                          // current pc pitch
 int               iLeftVolume;                        // left volume
 int               iLeftVolRaw;                        // left psx volume value
 int               bIgnoreLoop;                        // ignore loop bit, if an external loop address is used
 int               iMute;                              // mute mode
 int               iRightVolume;                       // right volume
 int               iRightVolRaw;                       // right psx volume value
 int               iRawPitch;                          // raw pitch (0...3fff)
 int               iIrqDone;                           // debug irq done flag
 int               s_1;                                // last decoding infos
 int               s_2;
 int               bRVBActive;                         // reverb active flag
 int               iRVBOffset;                         // reverb offset
 int               iRVBRepeat;                         // reverb repeat
 int               bNoise;                             // noise active flag
 int               bFMod;                              // freq mod (0=off, 1=sound channel, 2=freq channel)
 int               iRVBNum;                            // another reverb helper
 int               iOldNoise;                          // old noise val for this channel   
 ADSRInfo          ADSR;                               // active ADSR settings
 ADSRInfoEx_orig   ADSRX;                              // next ADSR settings (will be moved to active on sample start)
} SPUCHAN_orig;

typedef struct
{
 xa_decode_t xa;

 unsigned short  spuIrq;
 unsigned short  decode_pos;
 uint32_t   pSpuIrq;
 uint32_t   spuAddr;
 uint32_t   rvb_cur;
 uint16_t   xa_left;
 uint16_t   cdda_left;
 uint32_t   cycles_played;

 SPUCHAN_orig s_chan[MAXCHAN];   

 uint32_t   cycles_dma_end;
 uint32_t   decode_dirty_ch;
 uint32_t   dwNoiseVal;
 uint32_t   dwNoiseCount;
 uint32_t   XARepeat;
 uint32_t   XALastVal;
 uint32_t   last_keyon_cycles;
 uint32_t   rvb_sb[2][4];
 int32_t    interpolation; // which interpolation's data is in SPUCHAN_orig::SB

} SPUOSSFreeze_t;

// What the xa buffer still has to play, as it is, after SPUOSSFreeze_t, and
// where in the ring it plays from. A load otherwise feeds the last sector
// again, which gives back at most one sector where the buffer may hold more,
// and the machine that loads then has another amount waiting than the machine
// that saved. The place counts too: FeedXA treats a ring that fills up
// differently when the playing position is at its start.
typedef struct
{
 uint32_t   magic;
 uint32_t   count;                                     // samples that follow
 uint32_t   play_at;                                   // XAPlay - XAStart; ~0 when not kept
} SPUXaTail_t;

#define XA_TAIL_MAGIC 0x33584c52u                      // "RLX3"
#define XA_TAIL_MAX   12288                            // a sector of 9 408 and more

// The January copy's block: the magic and the count, no place in the ring,
// its samples played from the ring's start. Its states are read as it wrote
// them.
#define XA_TAIL_MAGIC_V1 0x31584c52u                   // "RLX1"
#define XA_TAIL_HEADER_V1 (2 * sizeof(uint32_t))

// And, after the xa samples, the output already mixed and not yet handed to
// the frontend, which happens once a frame. cycles_played counts it as
// played: a machine that loads the state without it never hands it out.
typedef struct
{
 uint32_t   magic;
 uint32_t   count;                                     // stereo samples that follow
} SPUOutTail_t;

#define OUT_TAIL_MAGIC 0x32584c52u                     // "RLX2"
#define OUT_TAIL_MAX   1024                            // at a frame's end, a few

// in SPUCHAN_orig::iIrqDone
#define CHAN_FLAG_STARTING    1
#define CHAN_FLAG_IGNORE_LOOP 2
#define CHAN_FLAG_DEAD        4
#define CHAN_FLAGS_SAVED      0x100

// The size of the header of the xa block after SPUOSSFreeze_t, as the state
// has it, or 0 when it has none, or one that does not fit in it.
static unsigned int xa_tail_header(const SPUFreeze_t *pF,
  const SPUOSSFreeze_t *pFO, unsigned int ossOffset)
{
 const SPUXaTail_t *tail = (const SPUXaTail_t *)(pFO + 1);
 unsigned int at = ossOffset + sizeof(*pFO), header;
 if (pF->Size < at + XA_TAIL_HEADER_V1)
  return 0;
 if (tail->magic == XA_TAIL_MAGIC)
  header = sizeof(SPUXaTail_t);
 else if (tail->magic == XA_TAIL_MAGIC_V1)
  header = XA_TAIL_HEADER_V1;
 else
  return 0;
 if (tail->count > XA_TAIL_MAX
     || pF->Size < at + header + tail->count * sizeof(uint32_t))
  return 0;
 return header;
}

////////////////////////////////////////////////////////////////////////

static void LoadStateV5(SPUOSSFreeze_t * pFO, uint32_t cycles);
static void LoadStateUnknown(uint32_t cycles); // unknown format

#define SB_FORMAT_MAGIC 0x73626201

// we want to retain compatibility between versions,
// so use original channel struct
static void save_channel(SPUCHAN_orig *d, const SPUCHAN *s, int ch)
{
 memset(d, 0, sizeof(*d));
 d->bNew = !!(spu.dwNewChannel & (1<<ch));
 d->iSBPos = s->iSBPos;
 d->spos = s->spos;
 d->sinc = s->sinc;
 assert(sizeof(d->SB) >= sizeof(spu.sb[ch]));
 d->SB[sizeof(d->SB) / sizeof(d->SB[0]) - 1] = SB_FORMAT_MAGIC;
 memcpy(d->SB, &spu.sb[ch], sizeof(spu.sb[ch]));
 d->iStart = (regAreaGetCh(ch, 6) & ~1) << 3;
 d->iCurr = 0; // set by the caller
 d->iLoop = 0; // set by the caller
 d->bOn = !!(spu.dwChannelsAudible & (1<<ch));
 d->bStop = s->ADSRX.State == ADSR_RELEASE;
 d->bReverb = s->bReverb;
 d->iActFreq = 1;
 d->iUsedFreq = 2;
 d->iLeftVolume = s->iLeftVolume;
 // this one is nasty but safe, save compat is important
 d->bIgnoreLoop = (s->prevflags ^ 2) << 1;
 d->iRightVolume = s->iRightVolume;
 d->iRawPitch = s->iRawPitch;
 d->s_1 = spu.sb[ch].decode[27]; // yes it's reversed
 d->s_2 = spu.sb[ch].decode[26];
 d->bRVBActive = s->bRVBActive;
 d->bNoise = s->bNoise;
 d->bFMod = s->bFMod;
 d->ADSRX.State = s->ADSRX.State;
 d->ADSRX.AttackModeExp = s->ADSRX.AttackModeExp;
 d->ADSRX.AttackRate = s->ADSRX.AttackRate;
 d->ADSRX.DecayRate = s->ADSRX.DecayRate;
 d->ADSRX.SustainLevel = s->ADSRX.SustainLevel;
 d->ADSRX.SustainModeExp = s->ADSRX.SustainModeExp;
 d->ADSRX.SustainIncrease = s->ADSRX.SustainIncrease;
 d->ADSRX.SustainRate = s->ADSRX.SustainRate;
 d->ADSRX.ReleaseModeExp = s->ADSRX.ReleaseModeExp;
 d->ADSRX.ReleaseRate = s->ADSRX.ReleaseRate;
 d->ADSRX.EnvelopeVol = (uint32_t)s->ADSRX.EnvelopeVol << 16;
 d->ADSRX.StepCounter = s->ADSRX.StepCounter;
 d->ADSRX.lVolume = d->bOn; // hmh
 // three flags the original struct has no place for, in a field it does
 // not use: a channel between its key on and its first block, a loop
 // address the game has set itself, and a silent channel that has stopped.
 // Without them a machine that loads the state mixes the envelope of a
 // starting channel at once, and may switch the channel off.
 d->iIrqDone = CHAN_FLAGS_SAVED;
 if (s->bStarting) d->iIrqDone |= CHAN_FLAG_STARTING;
 if (s->bIgnoreLoop) d->iIrqDone |= CHAN_FLAG_IGNORE_LOOP;
 if (spu.dwChannelDead & (1<<ch)) d->iIrqDone |= CHAN_FLAG_DEAD;
}

static void load_channel(SPUCHAN *d, const SPUCHAN_orig *s, int ch)
{
 memset(d, 0, sizeof(*d));
 if (s->bNew) spu.dwNewChannel |= 1<<ch;
 d->iSBPos = s->iSBPos;
 if ((uint32_t)d->iSBPos >= 28) d->iSBPos = 27;
 d->spos = s->spos;
 d->sinc = s->sinc;
 d->sinc_inv = 0;
 if (s->SB[sizeof(s->SB) / sizeof(s->SB[0]) - 1] == SB_FORMAT_MAGIC)
  memcpy(&spu.sb[ch], s->SB, sizeof(spu.sb[ch]));
 else {
  memset(&spu.sb[ch], 0, sizeof(spu.sb[ch]));
  spu.sb[ch].decode[27] = s->s_1; // yes it's reversed
  spu.sb[ch].decode[26] = s->s_2;
 }
 d->pCurr = (void *)((uintptr_t)s->iCurr & 0x7fff0);
 d->pLoop = (void *)((uintptr_t)s->iLoop & 0x7fff0);
 d->bReverb = s->bReverb;
 d->iLeftVolume = s->iLeftVolume;
 d->iRightVolume = s->iRightVolume;
 d->iRawPitch = s->iRawPitch;
 d->bRVBActive = s->bRVBActive;
 d->bNoise = s->bNoise;
 d->bFMod = s->bFMod;
 d->prevflags = (s->bIgnoreLoop >> 1) ^ 2;
 d->ADSRX.State = s->ADSRX.State;
 if (s->bStop) d->ADSRX.State = ADSR_RELEASE;
 d->ADSRX.AttackModeExp = s->ADSRX.AttackModeExp;
 d->ADSRX.AttackRate = s->ADSRX.AttackRate;
 d->ADSRX.DecayRate = s->ADSRX.DecayRate;
 d->ADSRX.SustainLevel = s->ADSRX.SustainLevel;
 d->ADSRX.SustainModeExp = s->ADSRX.SustainModeExp;
 d->ADSRX.SustainIncrease = s->ADSRX.SustainIncrease;
 d->ADSRX.SustainRate = s->ADSRX.SustainRate;
 d->ADSRX.ReleaseModeExp = s->ADSRX.ReleaseModeExp;
 d->ADSRX.ReleaseRate = s->ADSRX.ReleaseRate;
 d->ADSRX.EnvelopeVol = s->ADSRX.EnvelopeVol >> 16;
 d->ADSRX.StepCounter = s->ADSRX.StepCounter;
 if (s->bOn) spu.dwChannelsAudible |= 1<<ch;
 else d->ADSRX.EnvelopeVol = 0;
 if (s->iIrqDone & CHAN_FLAGS_SAVED)
  {
   d->bStarting = !!(s->iIrqDone & CHAN_FLAG_STARTING);
   d->bIgnoreLoop = !!(s->iIrqDone & CHAN_FLAG_IGNORE_LOOP);
   if (s->iIrqDone & CHAN_FLAG_DEAD) spu.dwChannelDead |= 1<<ch;
  }
}

// force load from regArea to variables
static void load_register(unsigned long reg, unsigned int cycles)
{
 unsigned short *r = &spu.regArea[((reg & 0xfff) - 0xc00) >> 1];
 *r ^= 1;
 SPUwriteRegister(reg, *r ^ 1, cycles);
}

////////////////////////////////////////////////////////////////////////
// SPUFREEZE: called by main emu on savestate load/save
////////////////////////////////////////////////////////////////////////

long DoFreeze(int ulFreezeMode, struct SPUFreeze * pF, unsigned short **ram,
 void * pF2, unsigned int cycles)
{
 SPUOSSFreeze_t * pFO = NULL;
 const SPUXaTail_t * xa_tail = NULL;
 sample_buf_rvb *sb_rvb = &spu.sb_rvb;
 unsigned int ossOffset = sizeof(SPUFreeze_t) + 512*1024; // when combined
 unsigned int cycles_played, tail_header = 0;
 int i, j;

 assert(sizeof(SPUOSSFreeze_t) + sizeof(SPUXaTail_t) + XA_TAIL_MAX * sizeof(uint32_t)
        + sizeof(SPUOutTail_t) + OUT_TAIL_MAX * 4 <= SPUFREEZE_F2_MAX_SIZE);
 if (ram)
  *ram = spu.spuMem;
 if (!pF || !pF2) return 0;                            // first check
 pFO = pF2;

#if defined(USE_ASYNC_SPU) || defined(WANT_THREAD_CODE)
 sb_rvb = (sample_buf_rvb *)&spu.sb_thread[MAXCHAN];
#endif
 if(ulFreezeMode)                                      // info or save?
  {//--------------------------------------------------//
   int xa_left = 0, cdda_left = 0;
   int xa_tail = 0, xa_kept = 1, out_tail;
   SPUXaTail_t * tail;
   SPUOutTail_t * out;
   // The sound unit is not run up to the present here: it would be the
   // taking of a state that moves the machine. One call mixes at most NSSIZE
   // samples, so after a frame longer than that the unit is behind, and a
   // machine that takes states would hand out its samples in other frames
   // than a machine that takes none. The state says how far the unit has
   // played (cycles_played), and a load goes on from there.

   out_tail = ((unsigned char *)spu.pS - spu.pSpuBuffer) / 4;
   if (out_tail < 0 || out_tail > OUT_TAIL_MAX)
    out_tail = 0;

   if(spu.XAPlay!=spu.XAFeed)                          // xa waiting to be played
    {
     xa_tail = spu.XAFeed - spu.XAPlay;
     if (xa_tail < 0)
      xa_tail = spu.XAEnd - spu.XAPlay + spu.XAFeed - spu.XAStart;
     if (xa_tail > XA_TAIL_MAX)
      xa_tail = 0, xa_kept = 0;                        // too much: the old way
    }

   if (ulFreezeMode == 1)
    {
     memset(pF, 0, sizeof(*pF));
     // filled field by field below, with some fields left alone: what
     // is left must not be what the buffer held, or a state loaded and
     // saved again differs from itself
     memset(pFO, 0, sizeof(*pFO));
    }

   strcpy(pF->PluginName, "PBOSS");
   pF->PluginVersion = 5;
   pF->Size = ossOffset + sizeof(SPUOSSFreeze_t)
            + sizeof(SPUXaTail_t)+xa_tail*sizeof(uint32_t)
            + sizeof(SPUOutTail_t)+out_tail*4;

   if(ulFreezeMode==2) return 1;                       // info mode? ok, bye
                                                       // save mode:
   regAreaGet(H_SPUctrl) = spu.spuCtrl;
   regAreaGet(H_SPUstat) = spu.spuStat;
   memcpy(pF->SPUPorts, spu.regArea, 0x200);

   if(spu.XAPlay!=spu.XAFeed)                          // some xa
    {
     xa_left = spu.XAFeed - spu.XAPlay;
     if (xa_left < 0)
      xa_left = spu.XAEnd - spu.XAPlay + spu.XAFeed - spu.XAStart;
     // the last sector's decoder, for the old way only: the block after
     // keeps the samples themselves, and an instance that loaded a state
     // has no decoder until the next sector comes
     if (!xa_kept && spu.xapGlobal)
      pFO->xa = *spu.xapGlobal;
    }
   else if (spu.CDDAPlay != spu.CDDAFeed)
    {
     // abuse the xa struct to store leftover cdda samples
     unsigned int *p = spu.CDDAPlay;
     cdda_left = spu.CDDAFeed - spu.CDDAPlay;
     if (cdda_left < 0)
      cdda_left = spu.CDDAEnd - spu.CDDAPlay + spu.CDDAFeed - spu.CDDAStart;
     if (cdda_left > sizeof(pFO->xa.pcm) / 4)
      cdda_left = sizeof(pFO->xa.pcm) / 4;
     if (p + cdda_left <= spu.CDDAEnd)
      memcpy(pFO->xa.pcm, p, cdda_left * 4);
     else {
      memcpy(pFO->xa.pcm, p, (spu.CDDAEnd - p) * 4);
      memcpy((char *)pFO->xa.pcm + (spu.CDDAEnd - p) * 4, spu.CDDAStart,
             (cdda_left - (spu.CDDAEnd - p)) * 4);
     }
     pFO->xa.nsamples = 0;
    }
   else
    memset(&pFO->xa, 0, sizeof(xa_decode_t));          // or clean xa

   pFO->spuIrq = spu.regArea[(H_SPUirqAddr - 0x0c00) / 2];
   if(spu.pSpuIrq) pFO->pSpuIrq = spu.pSpuIrq - spu.spuMemC;

   pFO->spuAddr=spu.spuAddr;
   if(pFO->spuAddr==0) pFO->spuAddr=0xbaadf00d;
   pFO->decode_pos = spu.decode_pos;
   pFO->rvb_cur = spu.rvb->CurrAddr;
   pFO->xa_left = xa_left;
   pFO->cdda_left = cdda_left;
   pFO->cycles_played = spu.cycles_played;
   pFO->cycles_dma_end = spu.cycles_dma_end;
   pFO->decode_dirty_ch = spu.decode_dirty_ch;
   pFO->dwNoiseVal = spu.dwNoiseVal;
   pFO->dwNoiseCount = spu.dwNoiseCount;
   pFO->XARepeat = spu.XARepeat;
   pFO->XALastVal = spu.XALastVal;
   pFO->last_keyon_cycles = spu.last_keyon_cycles;
   for (i = 0; i < 2; i++)
    memcpy(&pFO->rvb_sb[i], sb_rvb->sample[i], sizeof(pFO->rvb_sb[i]));
   pFO->interpolation = spu.interpolation;

   for(i=0;i<MAXCHAN;i++)
    {
     save_channel(&pFO->s_chan[i],&spu.s_chan[i],i);
     if(spu.s_chan[i].pCurr)
      pFO->s_chan[i].iCurr=spu.s_chan[i].pCurr-spu.spuMemC;
     if(spu.s_chan[i].pLoop)
      pFO->s_chan[i].iLoop=spu.s_chan[i].pLoop-spu.spuMemC;
    }

   tail = (SPUXaTail_t *)(pFO+1);
   tail->magic = XA_TAIL_MAGIC;
   tail->count = xa_tail;
   tail->play_at = xa_kept ? (uint32_t)(spu.XAPlay - spu.XAStart) : ~0u;
   if (xa_tail)
    {
     uint32_t * d = (uint32_t *)(tail+1);
     uint32_t * p = spu.XAPlay;
     for (i = 0; i < xa_tail; i++)
      {
       d[i] = *p++;
       if (p == spu.XAEnd) p = spu.XAStart;
      }
    }

   out = (SPUOutTail_t *)((uint32_t *)(tail+1) + xa_tail);
   out->magic = OUT_TAIL_MAGIC;
   out->count = out_tail;
   memcpy(out+1, spu.pSpuBuffer, out_tail * 4);

   return 1;
   //--------------------------------------------------//
  }
                                                       
 if(ulFreezeMode!=0) return 0;                         // bad mode? bye

 memcpy(spu.regArea, pF->SPUPorts, 0x200);
 spu.bMemDirty = 1;
 spu.spuCtrl = regAreaGet(H_SPUctrl);
 spu.spuStat = regAreaGet(H_SPUstat);

 if (!strcmp(pF->PluginName, "PBOSS") && pF->PluginVersion == 5)
   LoadStateV5(pFO, cycles);
 else {
   LoadStateUnknown(cycles);
   pFO = NULL;
 }

 // The registers written again below would first run the unit up to the
 // present, with half of the state in place, and the output of that is
 // thrown away further down. The unit is held where the state has it
 // until the load is done.
 cycles_played = spu.cycles_played;
 spu.cycles_played = cycles;
 // LoadStateV5 reads a count of zero as "the state does not say", which
 // is what a state from an old version has. A state with the blocks added
 // after SPUOSSFreeze_t always says: zero is a unit that has not played yet.
 if (pFO)
  tail_header = xa_tail_header(pF, pFO, ossOffset);
 if (tail_header)
  cycles_played = pFO->cycles_played;

 spu.XAPlay = spu.XAFeed = spu.XAStart;
 spu.CDDAPlay = spu.CDDAFeed = spu.CDDAStart;
 spu.cdClearSamples = 512;
 if (tail_header) {
  const SPUXaTail_t * tail = (const SPUXaTail_t *)(pFO+1);
  // this copy's block keeps the place in the ring, unless there was too
  // much to keep; the January copy's has the samples alone, from the start
  if (tail_header == sizeof(SPUXaTail_t)
      ? tail->play_at < (uint32_t)(spu.XAEnd - spu.XAStart)
      : tail->count != 0)
   xa_tail = tail;
 }
 if (xa_tail) {                                        // the xa buffer as it was
  const uint32_t * s = (const uint32_t *)((const unsigned char *)xa_tail + tail_header);
  uint32_t * p = spu.XAStart
   + (tail_header == sizeof(SPUXaTail_t) ? xa_tail->play_at : 0);
  spu.XAPlay = p;
  for (i = 0; i < (int)xa_tail->count; i++) {
   *p++ = s[i];
   if (p == spu.XAEnd) p = spu.XAStart;
  }
  spu.XAFeed = p;
 }
 else if (pFO && pFO->xa_left && pFO->xa.nsamples) {   // start xa again
  FeedXA(&pFO->xa);
  spu.XAPlay = spu.XAFeed - pFO->xa_left;
  if (spu.XAPlay < spu.XAStart)
   spu.XAPlay = spu.XAStart;
 }
 // the save keeps cd audio only when no xa is waiting, and the kept xa
 // block above says whether it was
 if (pFO && pFO->cdda_left && (xa_tail || !(pFO->xa_left && pFO->xa.nsamples))) {
  FeedCDDA((void *)pFO->xa.pcm, pFO->cdda_left * 4); // start cdda again
 }

 // not in old savestates
 spu.cycles_dma_end = 0;
 spu.decode_dirty_ch = spu.dwChannelsAudible & 0x0a;
 spu.dwNoiseVal = 0;
 spu.dwNoiseCount = 0;
 spu.XARepeat = 0;
 spu.XALastVal = 0;
 spu.last_keyon_cycles = cycles - 16*786u;
 spu.interpolation = -1;
 if (pFO && pF->Size >= ossOffset + offsetof(SPUOSSFreeze_t, rvb_sb)) {
  spu.cycles_dma_end = pFO->cycles_dma_end;
  spu.decode_dirty_ch = pFO->decode_dirty_ch;
  spu.dwNoiseVal = pFO->dwNoiseVal;
  spu.dwNoiseCount = pFO->dwNoiseCount;
  spu.XARepeat = pFO->XARepeat;
  spu.XALastVal = pFO->XALastVal;
  spu.last_keyon_cycles = pFO->last_keyon_cycles;
 }
 if (pFO && pF->Size >= ossOffset + sizeof(*pFO)) {
  for (i = 0; i < 2; i++)
   for (j = 0; j < 2; j++)
    memcpy(&sb_rvb->sample[i][j*4], pFO->rvb_sb[i], 4 * sizeof(sb_rvb->sample[i][0]));
  spu.interpolation = pFO->interpolation;
 }
 for (i = 0; i <= 2; i += 2)
  if (!regAreaGet(H_SPUcmvolL+i) && regAreaGet(H_SPUmvolL+i) < 0x8000u)
   regAreaRef(H_SPUcmvolL+i) = regAreaGet(H_SPUmvolL+i) << 1;

 // repair some globals
 for(i=0;i<=62;i+=2)
  load_register(H_Reverb+i, cycles);
 load_register(H_SPUReverbAddr, cycles);
 load_register(H_SPUrvolL, cycles);
 load_register(H_SPUrvolR, cycles);
 load_register(H_CDLeft, cycles);
 load_register(H_CDRight, cycles);

 // reverb
 spu.rvb->StartAddr = regAreaGet(H_SPUReverbAddr) << 2;
 if (spu.rvb->CurrAddr < spu.rvb->StartAddr)
  spu.rvb->CurrAddr = spu.rvb->StartAddr;

 ClearWorkingState();

 if (tail_header) {                                    // output waiting
  const SPUXaTail_t * tail = (const SPUXaTail_t *)(pFO+1);
  size_t after = tail_header + tail->count * sizeof(uint32_t);
  size_t at = ossOffset + sizeof(*pFO) + after;
  const SPUOutTail_t * out =
   (const SPUOutTail_t *)((const unsigned char *)tail + after);
  if (pF->Size >= at + sizeof(*out) && out->magic == OUT_TAIL_MAGIC
      && out->count <= OUT_TAIL_MAX && pF->Size >= at + sizeof(*out) + out->count * 4) {
   memcpy(spu.pSpuBuffer, out+1, out->count * 4);
   spu.pS = (short *)(spu.pSpuBuffer + out->count * 4);
  }
 }

 spu.cycles_played = cycles_played;
 spu.cdvolAfterLoad = 1;

 if (spu.spuCtrl & CTRL_IRQ)
  schedule_next_irq();

 return 1;
}

////////////////////////////////////////////////////////////////////////

static void LoadStateV5(SPUOSSFreeze_t * pFO, uint32_t cycles)
{
 int i;

 spu.pSpuIrq = spu.spuMemC + ((spu.regArea[(H_SPUirqAddr - 0x0c00) / 2] << 3) & ~0xf);

 if(pFO->spuAddr)
  {
   if (pFO->spuAddr == 0xbaadf00d) spu.spuAddr = 0;
   else spu.spuAddr = pFO->spuAddr & 0x7fffe;
  }
 spu.decode_pos = pFO->decode_pos & 0x1ff;
 spu.rvb->CurrAddr = pFO->rvb_cur;
 spu.cycles_played = pFO->cycles_played ? pFO->cycles_played : cycles;

 spu.dwNewChannel=0;
 spu.dwChannelsAudible=0;
 spu.dwChannelDead=0;
 for(i=0;i<MAXCHAN;i++)
  {
   load_channel(&spu.s_chan[i],&pFO->s_chan[i],i);

   spu.s_chan[i].pCurr+=(uintptr_t)spu.spuMemC;
   spu.s_chan[i].pLoop+=(uintptr_t)spu.spuMemC;
  }
}

////////////////////////////////////////////////////////////////////////

static void LoadStateUnknown(uint32_t cycles)
{
 int i;

 for(i=0;i<MAXCHAN;i++)
  {
   spu.s_chan[i].pLoop=spu.spuMemC;
  }

 spu.dwNewChannel=0;
 spu.dwChannelsAudible=0;
 spu.dwChannelDead=0;
 spu.pSpuIrq=spu.spuMemC;
 spu.cycles_played = cycles;

 for(i=0;i<0xc0;i++)
  {
   load_register(0x1f801c00 + i*2, cycles);
  }
}

////////////////////////////////////////////////////////////////////////
// vim:shiftwidth=1:expandtab
