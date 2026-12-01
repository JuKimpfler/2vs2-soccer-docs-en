#include <Arduino.h>
#include <AmazingMusic.h>

amazingSong_t emptySong = {
    {
        {0, 0, false, false}
    },
    0 // number of notes in the song
};

amazingSong_t amazingSongs[MAX_SONGS] = {
    emptySong, // Placeholder for song 0
    emptySong, // Placeholder for song 1
    emptySong, // Placeholder for song 2
    emptySong, // Placeholder for song 3
    emptySong, // Placeholder for song 4
    emptySong, // Placeholder for song 5
    emptySong, // Placeholder for song 6
    emptySong, // Placeholder for song 7
    emptySong, // Placeholder for song 8
    emptySong  // Placeholder for song 9
};




amazingSong_t AlleMeineEntchen = {
    {
        {NOTE_C4, 4, false, false},
        {NOTE_D4, 4, false, false},
        {NOTE_E4, 4, false, false},
        {NOTE_F4, 4, false, false},
        {NOTE_G4, 8, false, false},
        {NOTE_G4, 8, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_G4, 8, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_A4, 4, false, false},
        {NOTE_G4, 8, false, false},
        {NOTE_F4, 4, false, false},
        {NOTE_F4, 4, false, false},
        {NOTE_F4, 4, false, false},
        {NOTE_F4, 4, false, false},
        {NOTE_E4, 8, false, false},
        {NOTE_E4, 8, false, false},
        {NOTE_D4, 4, false, false},
        {NOTE_D4, 4, false, false},
        {NOTE_D4, 4, false, false},
        {NOTE_D4, 4, false, false},
        {NOTE_C4, 16, false, false}
    },
    32 // number of notes in the song
};
