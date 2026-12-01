#include <AmazingMusic.h>

void amazingMusic::connect(uint8_t pin, float freqA)
{
    _freqA = freqA;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    _pin = pin;
    _timer = 0;
    _tempo = 1000;
    loadSongs();
}

void amazingMusic::update()
{
    if (_timer > _noteLength * _tempo / 16 && _songIndex != 255)
        _timer = 0, playnextnote();

    if (_staccato && _timer > _noteLength * _tempo / 16 / 2)
        digitalWrite(_pin, LOW);

    if (!_tenuto && _timer > _noteLength * _tempo / 16 * 0.8)
        digitalWrite(_pin, LOW);

    if (millis() % 100 < 2 && false)
    {
        Serial.print("Note Index: ");
        Serial.print(_noteIndex);
        Serial.print("Song Index: ");
        Serial.print(_songIndex);
        Serial.print("Note Length: ");
        Serial.print(_noteLength);
        Serial.print("Tempo: ");
        Serial.print(_tempo);
        Serial.print("Timer: ");
        Serial.println(_timer);
    }
}

void amazingMusic::playnextnote()
{
    if (_songIndex == 255 || _noteIndex >= _songLength)
    {
        _songIndex = 255;
        _noteIndex = 0;
        digitalWrite(_pin, LOW);
        return;
    }

    if (_noteIndex == _songLength - 1)
    {
        digitalWrite(_pin, LOW);
        _noteIndex++;
        return;
    }

    _noteIndex++;
    analogWrite(_pin, getFrequency(_currentSong[_noteIndex].note));

    _noteLength = _currentSong[_noteIndex].length;
    _staccato = _currentSong[_noteIndex].staccato;
    _tenuto = _currentSong[_noteIndex].tenuto;

    Serial.print("Index: ");
    Serial.print(_noteIndex);
    Serial.print(" Playing note: ");
    Serial.print(_currentSong[_noteIndex].note);
    Serial.print(" Frequency: ");
    Serial.print(getFrequency(_currentSong[_noteIndex].note));
    Serial.print(" Length: ");
    Serial.print(_currentSong[_noteIndex].length);
    Serial.print(" ms: ");
    Serial.print(_currentSong[_noteIndex].length * _tempo / 16);
    Serial.print(" Staccato: ");
    Serial.print(_currentSong[_noteIndex].staccato);
    Serial.print(" Tenuto: ");
    Serial.println(_currentSong[_noteIndex].tenuto);

    if (millis() % 100 < 5 && false)
    {
        Serial.print("Playing note: ");
        Serial.print(_currentSong[_noteIndex].note);
        Serial.print(" Frequency: ");
        Serial.print(getFrequency(_currentSong[_noteIndex].note));
        Serial.print(" Length: ");
        Serial.print(_currentSong[_noteIndex].length);
        Serial.print(" Staccato: ");
        Serial.print(_currentSong[_noteIndex].staccato);
        Serial.print(" Tenuto: ");
        Serial.println(_currentSong[_noteIndex].tenuto);
    }
}

void amazingMusic::playNote(amazingNote_t note, uint8_t tempo)
{

    _noteLength = note.length;
    if (tempo != 255)
        _tempo = tempo;
    _staccato = note.staccato;
    _tenuto = note.tenuto;

    analogWrite(_pin, getFrequency(note.note));
    _timer = 0;
    _songIndex = 255;
    _noteIndex = 0;
}

void amazingMusic::startSong(uint8_t songIndex)
{
    if (songIndex >= MAX_SONGS)
        return;

    _songIndex = songIndex;
    _songLength = _songs[songIndex].length;
    memcpy(_currentSong, _songs[songIndex].notes, sizeof(amazingNote_t) * _songLength);
    _noteIndex = 0;
    _timer = 0;
    _tempo = 1000;
    playnextnote();
}