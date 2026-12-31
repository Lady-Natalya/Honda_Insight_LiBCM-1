//Copyright 2021-2024(c) John Sullivan
//github.com/doppelhub/Honda_Insight_LiBCM

/*
  Library created in February 2021
  by Arnaud Ouvrier (http://www.arnaudouvrier.fr)

  This is free and unencumbered software released into the public domain.
  For more information, see http://unlicense.org/ or
  the accompanying (un)LICENSE file

*/

//Low level I2C driver for 4x20 display

//JTS2doLater: Determine if LCD is connected (using NACK/ACK 9th bit)
//JTS2doLater: Can we add dummy bytes between real bytes, to allow I2C interrupt handler to handle entire "sendCMD()"?
//4x20 display I2C SCL is running at 100 kHz (100 kHz max)

#include "Arduino.h"
#include "Wire.h"
#include "lcd_I2C.h"
#include "libcm.h"

lcd_I2C_jts::lcd_I2C_jts(uint8_t address) { _i2cLcdAddress = address; }

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setRowOffsets(int row1, int row2, int row3, int row4)
{
    _rowOffsets[0] = row1;
    _rowOffsets[1] = row2;
    _rowOffsets[2] = row3;
    _rowOffsets[3] = row4;
}

/////////////////////////////////////////////////////////////////////////////////////////

//primary method to send data to display
//LCD operates in 4 bit mode
//split command byte into two data nibbles 
void lcd_I2C_jts::sendCmd(uint8_t data) //t=200 microseconds
{
    //data byte transmitted to display via two upper nibble
    uint8_t hiNibble = ((data   ) & DATA_PORTION) | _ctrlRegister;
    uint8_t loNibble = ((data<<4) & DATA_PORTION) | _ctrlRegister;

    Wire.beginTransmission(_i2cLcdAddress);

    Wire.write(hiNibble | EN_BIT); //data setup time
    Wire.write(hiNibble         ); //HD44780 latches on falling edge
    Wire.write(loNibble | EN_BIT); //data setup time
    Wire.write(loNibble         ); //HD44780 latches on falling edge

    Wire.endTransmission(); //blocks until writes finish

    delayMicroseconds(40); //probably unnecessary
}

/////////////////////////////////////////////////////////////////////////////////////////

// Set the state of a bit in the Control register
void lcd_I2C_jts::setCtrlRegisterBit(uint8_t bit, bool state)
{
    if (state) { _ctrlRegister |=  bit; }
    else       { _ctrlRegister &= ~bit; }
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setDsplRegisterBit(uint8_t bit, bool state)
{
    if (state) { _dsplRegister |=  bit; }
    else       { _dsplRegister &= ~bit; }
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setEntryModeBit(uint8_t bit, bool state)
{
    if (state) { _modeRegister |=  bit; }
    else       { _modeRegister &= ~bit; }
}

/////////////////////////////////////////////////////////////////////////////////////////

// write a byte to the I2C bus
size_t lcd_I2C_jts::write(uint8_t byte)
{
    _ctrlRegister |= RS_BIT; // Set register to DATA
    sendCmd(byte);
    _ctrlRegister &= ~RS_BIT; // Reset register to INSTRUCTION

    return 1;
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::sendNibble(uint8_t data)
{
    data |= _ctrlRegister;

    Wire.beginTransmission(_i2cLcdAddress);

    Wire.write(data | EN_BIT);
    Wire.write(data         ); //HD44780 latches on falling edge

    Wire.endTransmission(); //blocks until writes finish
}

/////////////////////////////////////////////////////////////////////////////////////////

//Initialize the LCD into 4-bit mode
void lcd_I2C_jts::initializationRoutine()
{
    //guarantee display is in 8-bit mode by spamming the same command three times
    //See p45 in HD44780 datasheet for delay explanation
    sendNibble(LCD_FUNCTIONSET | LCD_FUNCTIONSET_DL_BIT); delayMicroseconds(4200); //Attempt#1 handles potential power-on reset delay

    //JTS2doLater: split function here to remove 4.2 ms delay //top half -> begin() //bottom half -> new state in lcdState.c machine

    sendNibble(LCD_FUNCTIONSET | LCD_FUNCTIONSET_DL_BIT); delayMicroseconds( 110); //Attempt#2 handles potential nibble misalignment
    sendNibble(LCD_FUNCTIONSET | LCD_FUNCTIONSET_DL_BIT); delayMicroseconds(  40); //Attempt#3 guaranteed to succeed 

    //The above three commands guarantee HD44780U is now in 8-bit mode

    //set to 4-bit mode
    sendNibble(LCD_FUNCTIONSET);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setBacklight(bool state)
{
    setCtrlRegisterBit(BL_BIT, state);

    Wire.beginTransmission(_i2cLcdAddress);
    Wire.write(_ctrlRegister);
    Wire.endTransmission();
}

/////////////////////////////////////////////////////////////////////////////////////////

// set the function register
// bytemode = 0 -> 4-bit mode; twoLines = 1 -> 2 lines; font = 0 -> 5x8 dots, 1 = 5x10
void lcd_I2C_jts::setFctnRegister(uint8_t bytemode, uint8_t twoLines, uint8_t font)
{
    _fctnRegister = 0 | (bytemode << 4) | (twoLines << 3) | (font << 2);
    sendCmd(LCD_FUNCTIONSET | _fctnRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setDsplControl(uint8_t display, uint8_t cursor, uint8_t blink)
{
    _dsplRegister = 0 | (display << 2) | (cursor << 1) | blink;
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setEntryMode(uint8_t increment, uint8_t shift)
{
    _modeRegister = 0 | (increment << 1) | shift;
    sendCmd(LCD_ENTRYMODESET | _modeRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::setCursor(uint8_t col, uint8_t row)
{
    if ((row >= _rows) | (row >= 4)) { row = _rows - 1; }
    sendCmd(LCD_SETDDRAMADDR | (col + _rowOffsets[row]));
}

/////////////////////////////////////////////////////////////////////////////////////////

// Clear display
void lcd_I2C_jts::clear()
{
    sendCmd(LCD_CLEARDISPLAY);
    delay(2);
}

/////////////////////////////////////////////////////////////////////////////////////////

// Set cursor to 0;0 position
void lcd_I2C_jts::home()
{
    sendCmd(LCD_RETURNHOME);
    delay(2);
}

/////////////////////////////////////////////////////////////////////////////////////////

// Setting up and initializig the LCD 
void lcd_I2C_jts::begin(uint8_t cols, uint8_t rows, uint8_t font)
{
    Wire.begin();
 
  //TWBR = ((F_CPU / 400000UL) - 16) / 2; //400 kHz SCL //probably not reliable with 10' cable in noisy car
    TWBR = ((F_CPU / 200000UL) - 16) / 2; //200 kHz SCL
  //TWBR = ((F_CPU / 100000UL) - 16) / 2; //100 kHz SCL //default value

    Wire.setWireTimeout(1000, true); //waits up to 1000 microseconds
    _cols = cols;
    _rows = rows;
    _font = font;

    // set rows start address
    // (Remark: on a 20x4, incrementing the cursor col give this result:
    //   Line 1 -> Line 3 -> Line 2 -> Line 4)
    //  line 1, screen 1 [0x00 ; 0x13]
    //  line 2, screen 1 [0x40 ; 0x53]
    //  line 3, screen 1 [0x14 ; 0x27]
    //  line 4, screen 1 [0x54 ; 0x67]
    setRowOffsets(0x00, 0x40, 0x00 + cols, 0x40 + cols);

    Wire.beginTransmission(_i2cLcdAddress);
    Wire.write(0x00); //clear shift register data lines
    Wire.endTransmission();

    initializationRoutine();

    // first params(byte) = 0 -> Always 4bit
    setFctnRegister(0, (rows != 1), font);

    clear();
    setDsplControl(1, 0, 0);
    setEntryMode(1, 0);
    home();
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::createChar(uint8_t index, uint8_t character[])
{
    index &= 0x7; // 7 editable characters

    sendCmd(LCD_SETCGRAMADDR | (index << 3));
    _ctrlRegister |= RS_BIT; // Set register to DATA

    for (uint8_t i=0; i<8; i++) { sendCmd(character[i]); }
    _ctrlRegister &= ~RS_BIT; // Reset register to INSTRUCTION
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::selectScreen(uint8_t index)
{
    home();
    for (uint8_t i = 0; i < index * _cols; i++) { sendCmd(LCD_CURSORSHIFT | LCD_CURSORSHIFT_SC_BIT); }
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::backlight()   { setBacklight(true);  }
void lcd_I2C_jts::noBacklight() { setBacklight(false); }

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::display()
{
    setDsplRegisterBit(LCD_DISPLAYCONTROL_D_BIT, true);
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::noDisplay()
{
    setDsplRegisterBit(LCD_DISPLAYCONTROL_D_BIT, false);
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::blink()
{
    setDsplRegisterBit(LCD_DISPLAYCONTROL_B_BIT, true);
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////
    
void lcd_I2C_jts::noBlink()
{
    setDsplRegisterBit(LCD_DISPLAYCONTROL_B_BIT, false);
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::cursor()
{
    setDsplRegisterBit(LCD_DISPLAYCONTROL_C_BIT, true);
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::noCursor()
{
    setDsplRegisterBit(LCD_DISPLAYCONTROL_C_BIT, false);
    sendCmd(LCD_DISPLAYCONTROL | _dsplRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::leftToRight()
{
    setEntryModeBit(LCD_ENTRYMODESET_ID_BIT, true);
    sendCmd(LCD_ENTRYMODESET | _modeRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

//This is for text that flows Right to Left
void lcd_I2C_jts::rightToLeft()
{
    setEntryModeBit(LCD_ENTRYMODESET_ID_BIT, false);
    sendCmd(LCD_ENTRYMODESET | _modeRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::autoscroll(void)
{
    setEntryModeBit(LCD_ENTRYMODESET_S_BIT, true);
    sendCmd(LCD_ENTRYMODESET | _modeRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

// This will 'left justify' text from the cursor
void lcd_I2C_jts::noAutoscroll(void)
{
    setEntryModeBit(LCD_ENTRYMODESET_S_BIT, false);
    sendCmd(LCD_ENTRYMODESET | _modeRegister);
}

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::scrollDisplayLeft(void)  { sendCmd(LCD_CURSORSHIFT | LCD_CURSORSHIFT_SC_BIT); }
void lcd_I2C_jts::scrollDisplayRight(void) { sendCmd(LCD_CURSORSHIFT | LCD_CURSORSHIFT_RL_BIT | LCD_CURSORSHIFT_SC_BIT); }

/////////////////////////////////////////////////////////////////////////////////////////

void lcd_I2C_jts::command(uint8_t value) { sendCmd(value); }

/////////////////////////////////////////////////////////////////////////////////////////
