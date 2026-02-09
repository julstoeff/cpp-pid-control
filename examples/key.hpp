#pragma once

#include <iostream>
#include <optional>

#ifdef _WIN32
    #include <conio.h>
#else
    #include <termios.h>
    #include <unistd.h>
    #include <fcntl.h>
#endif

namespace Input {

enum class Key {
    Up,
    Down,
    Right,
    Left,
    Exit
};

namespace Detail {
    constexpr int WinUp = 72;
    constexpr int WinDown = 80;
    constexpr int WinRight = 77;
    constexpr int WinLeft = 75; 
    constexpr int Esc = 27;
}

// Reads a character without waiting for the Enter key (cross-platform).
inline int getRawChar() {
#ifdef _WIN32
    return _getch();
#else
    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    int ch = getchar();
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    return ch;
#endif
}

// Checks if a key is currently in the buffer (non-blocking).
inline bool isKeyPressed() {
#ifdef _WIN32
    return _kbhit() != 0;
#else
    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    
    int oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);
    
    int ch = getchar();
    
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    fcntl(STDIN_FILENO, F_SETFL, oldf);
    
    if (ch != EOF) {
        ungetc(ch, stdin);
        return true;
    }
    return false;
#endif
}

// Main function to get key input.
[[nodiscard]] inline std::optional<Key> getKeyInput() {
    if (!isKeyPressed()) {
        return std::nullopt;
    }

    int key = getRawChar();

    if (key == 'q' || key == 'Q') {
        return Key::Exit;
    }

    // Windows Arrow Keys (0 or 224 prefix)
    if (key == 0 || key == 224) {
        key = getRawChar();
        if (key == Detail::WinUp) return Key::Up;
        if (key == Detail::WinDown) return Key::Down;
        if (key == Detail::WinRight) return Key::Right;
        if (key == Detail::WinLeft) return Key::Left;
    } 
    // Linux/POSIX Escape Sequences (\033[A)
    else if (key == Detail::Esc) {
        if (isKeyPressed() && getRawChar() == '[') {
            key = getRawChar();
            if (key == 'A') return Key::Up;
            if (key == 'B') return Key::Down;
            if (key == 'C') return Key::Right;
            if (key == 'D') return Key::Left;
        }
    }

    return std::nullopt;
}

struct ScopedTermMode {
#ifndef _WIN32
    struct termios orig;
    ScopedTermMode() {
        tcgetattr(STDIN_FILENO, &orig);
        struct termios raw = orig;
        raw.c_lflag &= ~ECHO; 
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
    ~ScopedTermMode() {
        tcsetattr(STDIN_FILENO, TCSANOW, &orig); 
    }
#else
    ScopedTermMode() {} 
#endif
};

} // namespace Input