#pragma once

#include <Arduino.h>
#include <elapsedMillis.h>

#define MAX_SONGS 10
#define MAX_NOTES 1024

struct amazingNote_t
{
    uint8_t note;
    uint8_t length; // duration of note in 1/16th Note
    bool staccato, tenuto;
};

struct amazingSong_t
{
    amazingNote_t notes[MAX_NOTES]; // Assuming a maximum of 1024 notes in a song
    uint16_t length;                // number of notes in the song
};

enum AmazingNotes
{
    NOTE_A3 = 1,
    NOTE_A3S = 2,
    NOTE_H3B = 2,
    NOTE_H3 = 3,
    NOTE_C4 = 4,
    NOTE_C4S = 5,
    NOTE_D4B = 5,
    NOTE_D4 = 6,
    NOTE_D4S = 7,
    NOTE_E4B = 7,
    NOTE_E4 = 8,
    NOTE_F4 = 9,
    NOTE_F4S = 10,
    NOTE_G4B = 10,
    NOTE_G4 = 11,
    NOTE_G4S = 12,
    NOTE_A4B = 12,
    NOTE_A4 = 13,
    NOTE_A4S = 14,
    NOTE_H4B = 14,
    NOTE_H4 = 15,
    NOTE_C5 = 16,
    NOTE_C5S = 17,
    NOTE_D5B = 17,
    NOTE_D5 = 18,
    NOTE_D5S = 19,
    NOTE_E5B = 19,
    NOTE_E5 = 20,
    NOTE_F5 = 21,
    NOTE_F5S = 22,
    NOTE_G5B = 22,
    NOTE_G5 = 23,
    NOTE_G5S = 24,
    NOTE_A5B = 24,
    NOTE_A5 = 25,
    NOTE_A5S = 26,
    NOTE_B5B = 26,
    NOTE_B5 = 27,
    NOTE_C6 = 28,
    NOTE_C6S = 29,
    NOTE_D6B = 29,
    NOTE_D6 = 30,
    NOTE_D6S = 31,
    NOTE_E6B = 31,
    NOTE_E6 = 32,
    NOTE_F6 = 33,
    NOTE_F6S = 34,
    NOTE_G6B = 34,
    NOTE_G6 = 35,
    NOTE_G6S = 36,
    NOTE_A6B = 36,
    NOTE_A6 = 37,
    NOTE_A6S = 38,
    NOTE_B6B = 38,
    NOTE_B6 = 39,
    NOTE_C7 = 40
};

amazingNote_t AmazingNoteC4 = {NOTE_C4, 4, false, false};
amazingNote_t AmazingNoteC4S = {NOTE_C4S, 4, false, false};
amazingNote_t AmazingNoteD4 = {NOTE_D4, 4, false, false};
amazingNote_t AmazingNoteD4S = {NOTE_D4S, 4, false, false};
amazingNote_t AmazingNoteE4 = {NOTE_E4, 4, false, false};
amazingNote_t AmazingNoteF4 = {NOTE_F4, 4, false, false};
amazingNote_t AmazingNoteF4S = {NOTE_F4S, 4, false, false};
amazingNote_t AmazingNoteG4 = {NOTE_G4, 4, false, false};
amazingNote_t AmazingNoteG4S = {NOTE_G4S, 4, false, false};
amazingNote_t AmazingNoteA4 = {NOTE_A4, 4, false, false};
amazingNote_t AmazingNoteA4S = {NOTE_A4S, 4, false, false};
amazingNote_t AmazingNoteH4 = {NOTE_H4, 4, false, false};
amazingNote_t AmazingNoteC5 = {NOTE_C5, 4, false, false};


// Declared here, defined once in AmazingMusic.cpp (avoids "multiple definition"
// linker errors when this header is included from more than one .cpp file).
extern amazingSong_t amazingSongs[MAX_SONGS];
extern amazingSong_t AlleMeineEntchen;

class amazingMusic
{
private:
    float _freqA; // A4 frequency in Hz
    int _pin;
    elapsedMillis _timer;
    uint8_t _noteLength; // duration of note in 1/16th Note
    int _tempo = 1000;   // duration of 4 quarter notes in milliseconds
    bool _staccato, _tenuto;

    amazingSong_t _songs[MAX_SONGS]; // Assuming a maximum of 10 songs

    amazingNote_t _currentSong[MAX_NOTES]; // Assuming a maximum of 1024 notes in a song
    uint8_t _songIndex = 255;
    uint16_t _songLength = 0;
    uint16_t _noteIndex = 0;

    void playnextnote();

public:
    uint8_t getFrequency(uint8_t note) { return (uint8_t)(_freqA * pow((double)(((double)note - 69.0) / 12.0), (double)2.0)); }

    void connect(uint8_t pin, float freqA = 220.0);
    void loadSongs()
    {
        memcpy(_songs, amazingSongs, sizeof(amazingSong_t) * MAX_SONGS);
    }
    void update();
    void startSong(uint8_t songIndex);
    void playNote(amazingNote_t note, uint8_t tempo = 255);
};
