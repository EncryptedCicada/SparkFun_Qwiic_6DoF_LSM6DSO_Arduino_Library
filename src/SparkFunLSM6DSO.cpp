/******************************************************************************
SparkFunLSM6DSO.cpp
LSM6DSO Arduino and Teensy Driver

Marshall Taylor @ SparkFun Electronics
May 20, 2015
https://github.com/sparkfun/LSM6DSO_Breakout
https://github.com/sparkfun/SparkFun_LSM6DSO_Arduino_Library

Resources:
Uses Wire.h for i2c operation
Uses SPI.h for SPI operation
Either can be omitted if not used

Development environment specifics:
Arduino IDE 1.6.4
Teensy loader 1.23
0
This code is released under the [MIT License](http://opensource.org/licenses/MIT).

Please review the LICENSE.md file included with this example. If you have any questions 
or concerns with licensing, please contact techsupport@sparkfun.com.

Distributed as-is; no warranty is given.
******************************************************************************/


#include "SparkFunLSM6DSO.h"

LSM6DSOCore::LSM6DSOCore() { }

status_t LSM6DSOCore::beginCore(uint8_t deviceAddress, TwoWire &i2cPort)
{


  commInterface = I2C_MODE; 
  _i2cPort = &i2cPort;
  I2CAddress = deviceAddress;

	uint8_t partID;
	status_t returnError = readRegister(&partID, WHO_AM_I_REG);
	if( partID != 0x6C && returnError != IMU_SUCCESS)
		return returnError;
  else
    return IMU_SUCCESS;

}

status_t LSM6DSOCore::beginSPICore(uint8_t csPin, uint32_t spiPortSpeed, SPIClass &spiPort){

  commInterface = SPI_MODE;
  _spiPort = &spiPort; 
  chipSelectPin = csPin; 

#ifdef __AVR__
    mySpiSettings = SPISettings(spiPortSpeed, MSBFIRST, SPI_MODE1);
#endif
		// MODE0 for Teensy 3.1 operation
#ifdef __MK20DX256__
    mySpiSettings = SPISettings(spiPortSpeed, MSBFIRST, SPI_MODE0);
#endif
		
#ifdef ESP32
    mySpiSettings = SPISettings(spiPortSpeed, SPI_MSBFIRST, SPI_MODE0);
#endif

  pinMode(chipSelectPin, OUTPUT);
  digitalWrite(chipSelectPin, HIGH);

	uint8_t partID;
	readRegister(&partID, WHO_AM_I_REG);
	if( partID != 0x6C )
		return IMU_HW_ERROR;
  else
    return IMU_SUCCESS;
}

//****************************************************************************//
//
//  ReadRegisterRegion
//
//  Parameters:
//    *outputPointer -- Pass &variable (base address of) to save read data to
//    address -- register to read
//    numBytes -- number of bytes to read
//
//  Note:  Does not know if the target memory space is an array or not, or
//    if there is the array is big enough.  if the variable passed is only
//    two bytes long and 3 bytes are requested, this will over-write some
//    other memory!
//
//****************************************************************************//
status_t LSM6DSOCore::readMultipleRegisters(uint8_t outputPointer[], uint8_t address, uint8_t numBytes)
{

	status_t returnError;
  uint8_t byteReturn;

	switch( commInterface ){

    case I2C_MODE:

      _i2cPort->beginTransmission(I2CAddress);
      _i2cPort->write(address);
      if( _i2cPort->endTransmission(false) != 0 )
        return IMU_HW_ERROR;

      byteReturn = _i2cPort->requestFrom(static_cast<uint8_t>(I2CAddress), static_cast<uint8_t>(numBytes));

      if( byteReturn == 0 )
        return IMU_HW_ERROR;

      for(size_t i = 0; i < numBytes; i++){
         outputPointer[i] =  _i2cPort->read(); 
      }

      return IMU_SUCCESS;

    case SPI_MODE:

      _spiPort->beginTransaction(mySpiSettings);
      digitalWrite(chipSelectPin, LOW);

      _spiPort->transfer(address | SPI_READ_COMMAND);

      for(size_t i = 0; i < numBytes; i++ ) {
        outputPointer[i] = _spiPort->transfer(0x00); // receive a byte as character
      }

      digitalWrite(chipSelectPin, HIGH);
      _spiPort->endTransaction();

      return IMU_SUCCESS;

    default:
      return IMU_GENERIC_ERROR;

  }
}

//****************************************************************************//
//  readRegister
//
//  Parameters:
//    *outputPointer -- Pass &variable (address of) to save read data to
//    address -- register to read
//****************************************************************************//
status_t LSM6DSOCore::readRegister(uint8_t* outputPointer, uint8_t address) {

	status_t returnError; 
  uint8_t byteReturn;

	switch (commInterface) {

	case I2C_MODE:
    
		_i2cPort->beginTransmission(I2CAddress);
		_i2cPort->write(address);
		if( _i2cPort->endTransmission() != 0 )
			return IMU_HW_ERROR;

		byteReturn  = _i2cPort->requestFrom(static_cast<uint8_t>(I2CAddress), static_cast<uint8_t>(1));
    
    if( byteReturn == 0 )
      return IMU_HW_ERROR;

    *outputPointer = _i2cPort->read(); // receive a byte as a proper uint8_t

    return IMU_SUCCESS;

	case SPI_MODE:
		// take the chip select low to select the device:
		digitalWrite(chipSelectPin, LOW);
    _spiPort->beginTransaction(mySpiSettings); 

		_spiPort->transfer(address | SPI_READ_COMMAND);
		*outputPointer = _spiPort->transfer(0x00);

		digitalWrite(chipSelectPin, HIGH);
    _spiPort->endTransaction(); 
		
      return IMU_SUCCESS; 
	
  default:
    return IMU_GENERIC_ERROR;
  }

}

//****************************************************************************//
//  readRegisterInt16
//
//  Parameters:
//    *outputPointer -- Pass &variable (base address of) to save read data to
//    address -- register to read
//****************************************************************************//
status_t LSM6DSOCore::readRegisterInt16(int16_t* outputPointer, uint8_t address) 
{
	uint8_t myBuffer[2];
	status_t returnError = readMultipleRegisters(myBuffer, address, 2);  //Does memory transfer
	int16_t output = myBuffer[0] | static_cast<uint16_t>(myBuffer[1] << 8);
	
	*outputPointer = output;
	return returnError;
}

//****************************************************************************//
//  writeRegister
//
//  Parameters:
//    address -- register to write
//    dataToWrite -- 8 bit data to write to register
//****************************************************************************//
status_t LSM6DSOCore::writeRegister(uint8_t address, uint8_t dataToWrite) {

	status_t returnError;

	switch (commInterface) {

    case I2C_MODE:
      //Write the byte
      _i2cPort->beginTransmission(I2CAddress);
      _i2cPort->write(address);
      _i2cPort->write(dataToWrite);
      if( _i2cPort->endTransmission() != 0 )
        return IMU_HW_ERROR;
      break;

    case SPI_MODE:
      // take the chip select low to select the device:
      _spiPort->beginTransaction(mySpiSettings); 
      digitalWrite(chipSelectPin, LOW);

      _spiPort->transfer(address);
      _spiPort->transfer(dataToWrite);

      digitalWrite(chipSelectPin, HIGH);
      _spiPort->endTransaction(); 
      break;

    default:
      break;

	}

	return IMU_SUCCESS;
}

//****************************************************************************//
//  writeMultipleRegisters
//
//  Parameters:
//    inputPointer -- array to be written to device
//    address -- register to write
//    numBytes -- number of bytes contained in the array
//****************************************************************************//
status_t LSM6DSOCore::writeMultipleRegisters(uint8_t inputPointer[], uint8_t address, uint8_t numBytes) {

	status_t returnError;

	switch( commInterface ){

    case I2C_MODE:

      _i2cPort->beginTransmission(I2CAddress);
      _i2cPort->write(address);

      for(size_t i = 0; i < numBytes; i++){
         _i2cPort->write(inputPointer[i]); 
      }

      if( _i2cPort->endTransmission() != 0 )
        return IMU_HW_ERROR;
      else
        return IMU_SUCCESS;

    case SPI_MODE:

      _spiPort->beginTransaction(mySpiSettings);
      digitalWrite(chipSelectPin, LOW);

      _spiPort->transfer(inputPointer, 2);

      digitalWrite(chipSelectPin, HIGH);
      _spiPort->endTransaction();

      return IMU_SUCCESS;

    default:
      return IMU_GENERIC_ERROR;

  }
}

//****************************************************************************//
//
//  Generic Sensor Hub (I2C Master) Pipeline
//
//****************************************************************************//
#ifdef ENABLE_SENSOR_HUB_FEATURE
// Writes a single byte to an external I2C slave via the LSM6DSO
bool LSM6DSO::writeSensorHubRegister(uint8_t slaveAddr, uint8_t reg, uint8_t data) {
    uint8_t tempVal;
    
    readRegister(&tempVal, FUNC_CFG_ACCESS);
    writeRegister(FUNC_CFG_ACCESS, tempVal | 0x40);

    writeRegister(SLV0_ADD, (slaveAddr << 1) & 0xFE);
    writeRegister(SLV0_SUBADD, reg);
    writeRegister(DATAWRITE_SLV0, data);
    writeRegister(SLV0_CONFIG, 0x00); // 0 length means write mode

    writeRegister(FUNC_CFG_ACCESS, tempVal & ~0x40);

    setAccelDataRate(0); // Pause accel
    readRegister(&tempVal, MASTER_CONFIG);
    writeRegister(MASTER_CONFIG, tempVal | 0x01); // Enable Master
    setAccelDataRate(104); // Generate clock pulses

    // Wait for completion
    bool complete = false;
    for (int i = 0; i < 100; i++) {
        delay(20);
        readRegister(&tempVal, STATUS_MASTER_MAINPAGE);
        if (tempVal & 0x01) { 
            complete = true;
            break;
        }
    }

    readRegister(&tempVal, MASTER_CONFIG);
    writeRegister(MASTER_CONFIG, tempVal & ~0x01); // Disable Master
    setAccelDataRate(0);

    return complete;
}

// Reads up to 7 bytes from an external I2C slave via the LSM6DSO
bool LSM6DSO::readSensorHubRegister(uint8_t slaveAddr, uint8_t reg, uint8_t* data, uint8_t len) {
    if (len > 7) len = 7;

    uint8_t tempVal;
    
    readRegister(&tempVal, FUNC_CFG_ACCESS);
    writeRegister(FUNC_CFG_ACCESS, tempVal | 0x40);

    // Configure Slave 0 to Read (Shift 7-bit address left, R/W bit = 1)
    writeRegister(SLV0_ADD, (slaveAddr << 1) | 0x01); 
    writeRegister(SLV0_SUBADD, reg);
    writeRegister(SLV0_CONFIG, len & 0x07); 

    // Disable Sensor Hub access
    writeRegister(FUNC_CFG_ACCESS, tempVal & ~0x40);

    // Trigger the transaction
    setAccelDataRate(0);
    readRegister(&tempVal, MASTER_CONFIG);
    writeRegister(MASTER_CONFIG, tempVal | 0x01);
    setAccelDataRate(104); 

    // Wait for completion
    bool complete = false;
    for (int i = 0; i < 100; i++) {
        delay(20);
        readRegister(&tempVal, STATUS_MASTER_MAINPAGE);
        if (tempVal & 0x01) { 
            complete = true;
            break;
        }
    }

    // Clean up
    readRegister(&tempVal, MASTER_CONFIG);
    writeRegister(MASTER_CONFIG, tempVal & ~0x01);
    setAccelDataRate(0);

    // Extract data from Sensor Hub registers
    if (complete) {
        readRegister(&tempVal, FUNC_CFG_ACCESS);
        writeRegister(FUNC_CFG_ACCESS, tempVal | 0x40); 
        
        for(uint8_t i = 0; i < len; i++) {
            readRegister(&data[i], SENSOR_HUB_1 + i);
        }
        
        writeRegister(FUNC_CFG_ACCESS, tempVal & ~0x40); 
    }

    return complete;
}

// Configures the Sensor Hub to automatically read a slave device into the FIFO
bool LSM6DSO::configureSensorHubContinuousRead(uint8_t slaveAddr, uint8_t reg, uint8_t len, uint8_t batchRate) {
    if (len > 7) len = 7;

    uint8_t tempVal;
    readRegister(&tempVal, FUNC_CFG_ACCESS);
    writeRegister(FUNC_CFG_ACCESS, tempVal | 0x40); // Enable SH access

    // Configure Slave 0 Read pipeline
    writeRegister(SLV0_ADD, (slaveAddr << 1) | 0x01);   
    writeRegister(SLV0_SUBADD, reg); 
    writeRegister(SLV0_CONFIG, len & 0x07); 
    
    writeRegister(FUNC_CFG_ACCESS, tempVal & ~0x40); // Disable SH access

    // Set the FIFO batching rate for Slave 0 (Default to 13Hz: 0x40)
    readRegister(&tempVal, COUNTER_BDR_REG1);
    tempVal &= 0x3F; 
    tempVal |= batchRate; 
    writeRegister(COUNTER_BDR_REG1, tempVal);

    return true;
}

// Pulls the absolute freshest data directly from the Sensor Hub output registers
bool LSM6DSO::readSensorHubLive(uint8_t* buffer, uint8_t len) {
    if (len > 18) len = 18; // The chip only has 18 Sensor Hub registers

    uint8_t tempVal;
    
    // Enable access to Sensor Hub embedded registers
    readRegister(&tempVal, FUNC_CFG_ACCESS);
    writeRegister(FUNC_CFG_ACCESS, tempVal | 0x40);

    // Read the live data
    for (int i = 0; i < len; i++) {
        readRegister(&buffer[i], SENSOR_HUB_1 + i);
    }

    // Disable embedded register access
    writeRegister(FUNC_CFG_ACCESS, tempVal & ~0x40);
    
    return true;
}
#endif /* ENABLE_SENSOR_HUB_FEATURE */

status_t LSM6DSOCore::enableEmbeddedFunctions(bool enable)
{
  uint8_t tempVal; 
  readRegister(&tempVal, FUNC_CFG_ACCESS);
  
  tempVal &= 0x7F;

  if( enable )
    tempVal |= 0x80;  
  else
    tempVal &= ~0x80;

	status_t returnError = writeRegister( FUNC_CFG_ACCESS, tempVal );
	return returnError;
}

//****************************************************************************//
//
//  Main user class -- wrapper for the core class + maths
//
//  Construct with same rules as the core ( uint8_t busType, uint8_t inputArg )
//
//****************************************************************************//
LSM6DSO::LSM6DSO() 
{
	//Construct with these default imuSettings

	imuSettings.gyroEnabled = true;  //Can be 0 or 1
	imuSettings.gyroRange = 500;   //Max deg/s.  Can be: 125, 250, 500, 1000, 2000
	imuSettings.gyroSampleRate = 416;   //Hz.  Can be: 13, 26, 52, 104, 208, 416, 833, 1666
	imuSettings.gyroBandWidth = 400;  //Hz.  Can be: 50, 100, 200, 400;
	imuSettings.gyroFifoEnabled = 1;  //Set to include gyro in FIFO
	imuSettings.gyroAccelDecimation = 1;  //Set to include gyro in FIFO

	imuSettings.accelEnabled = true;
	imuSettings.accelRange = 8;      //Max G force readable.  Can be: 2, 4, 8, 16
	imuSettings.accelSampleRate = 416;  //Hz.  Can be: 1.6 (16), 12.5 (125), 26, 52, 104, 208, 416, 833, 1660, 3330, 6660
	imuSettings.accelFifoEnabled = 1;  //Set to include accelerometer in the FIFO

  imuSettings.fifoEnabled = true;
	imuSettings.fifoThreshold = 3000;  //Can be 0 to 4096 (16 bit bytes)
	imuSettings.fifoSampleRate = 416; 
	imuSettings.fifoModeWord = 0;  //Default off

	allOnesCounter = 0;
	nonSuccessCounter = 0;


}

bool LSM6DSO::begin(uint8_t address, TwoWire &i2cPort){

  if( address != DEFAULT_ADDRESS && address != ALT_ADDRESS )
    return false;

  uint8_t regVal;
	status_t returnError = beginCore(address, i2cPort);
  if( returnError != IMU_SUCCESS )
    return false;
  else
    return true; 
  
}

bool LSM6DSO::beginSPI(uint8_t csPin, uint32_t spiPortSpeed, SPIClass &spiPort){


	status_t returnError = beginSPICore(csPin, spiPortSpeed, spiPort);
  if( returnError != IMU_SUCCESS )
    return false;
  else
    return true; 
}

bool LSM6DSO::initialize(uint8_t settings){

  setIncrement();

  if( settings == BASIC_SETTINGS ){
    setAccelRange(8);
    setAccelDataRate(416);
    setGyroRange(500);
    setGyroDataRate(416);
    setBlockDataUpdate(true);
  }
  else if( settings == SOFT_INT_SETTINGS ){
    setAccelRange(8);
    setAccelDataRate(416);
    setGyroRange(500);
    setGyroDataRate(416);
  }
  else if( settings == HARD_INT_SETTINGS ){
    setInterruptOne(INT1_DRDY_XL_ENABLED);
    setInterruptTwo(INT2_DRDY_G_ENABLED); 
    setAccelRange(8);
    setAccelDataRate(416);
    setGyroRange(500);
    setGyroDataRate(416);
  }
  else if( settings == FIFO_SETTINGS ){
    setFifoDepth(500); // bytes
    //setTSDecimation(); // FIFO_CTRL4
    //getSamplesStored(); // FIFO_STATUS1 and STATUS2
    setAccelBatchDataRate(417);
    setGyroBatchDataRate(417);
    setFifoMode(FIFO_MODE_STOP_WHEN_FULL);  
    setAccelRange(8);
    setAccelDataRate(833);
    setGyroRange(500);
    setGyroDataRate(833);
  }
  else if( settings == PEDOMETER_SETTINGS ){
    enableEmbeddedFunctions(true);
    setAccelDataRate(52);
    enablePedometer(true);
  }
  else if( settings == TAP_SETTINGS ){
    setAccelRange(2);
    setAccelDataRate(417); // Must be at least 417
    enableTap(true, true, true, true);
    setTapDirPrior( TAP_PRIORITY_YXZ );
    setXThreshold(9);
    configureTap(0x06);
    routeHardInterOne(INT1_SINGLE_TAP_ENABLED);
    //setTapClearOnRead(true); //TAP_CFG0
  }
  else if( settings == FREE_FALL_SETTINGS ){
    enableEmbeddedFunctions(true);
    //setFreeFall(true);
   // getFreeFall();
  }

  return true;

}

status_t LSM6DSO::beginSettings() {

	uint8_t dataToWrite = 0;  //Temporary variable

	//Setup the accelerometer******************************
	dataToWrite = 0; //Start Fresh!
	if ( imuSettings.accelEnabled == 1) {
    //Range
		switch (imuSettings.accelRange) {
		case 2:
			dataToWrite |= FS_XL_2g;
			break;
		case 4:
			dataToWrite |= FS_XL_4g;
			break;
		case 8:
			dataToWrite |= FS_XL_8g;
			break;
		default:  //set default case to 16(max)
		case 16:
			dataToWrite |= FS_XL_16g;
			break;
		}
		// Accelerometer ODR
		switch (imuSettings.accelSampleRate) {
		case 16:
			dataToWrite |= ODR_XL_1_6Hz;
			break;
		case 125:
			dataToWrite |= ODR_XL_12_5Hz;
			break;
		case 26:
			dataToWrite |= ODR_XL_26Hz;
			break;
		case 52:
			dataToWrite |= ODR_XL_52Hz;
			break;
		default:  //Set default to 104
		case 104:
			dataToWrite |= ODR_XL_104Hz;
			break;
		case 208:
			dataToWrite |= ODR_XL_208Hz;
			break;
		case 416:
			dataToWrite |= ODR_XL_416Hz;
			break;
		case 833:
			dataToWrite |= ODR_XL_833Hz;
			break;
		case 1660:
			dataToWrite |= ODR_XL_1660Hz;
			break;
		case 3330:
			dataToWrite |= ODR_XL_3330Hz;
			break;
		case 6660:
			dataToWrite |= ODR_XL_6660Hz;
			break;
		}
	}

  // Write Accelerometer Settings....
	writeRegister(CTRL1_XL, dataToWrite);

	//Setup the gyroscope**********************************************
	dataToWrite = 0; // Clear variable

	if ( imuSettings.gyroEnabled == 1) {
		switch (imuSettings.gyroRange) {
		case 125:
			dataToWrite |=  FS_G_125dps;
			break;
		case 245:
			dataToWrite |=  FS_G_250dps;
			break;
		case 500:
			dataToWrite |=  FS_G_500dps;
			break;
		case 1000:
			dataToWrite |=  FS_G_1000dps;
			break;
		default:  //Default to full 2000DPS range
		case 2000:
			dataToWrite |=  FS_G_2000dps;
			break;
		}
		switch (imuSettings.gyroSampleRate) { 
		case 125:
			dataToWrite |= ODR_GYRO_12_5Hz;
			break;
		case 26:
			dataToWrite |= ODR_GYRO_26Hz;
			break;
		case 52:
			dataToWrite |= ODR_GYRO_52Hz;
			break;
		default:  //Set default to 104
		case 104:
			dataToWrite |= ODR_GYRO_104Hz;
			break;
		case 208:
			dataToWrite |= ODR_GYRO_208Hz;
			break;
		case 416:
			dataToWrite |= ODR_GYRO_416Hz;
			break;
		case 833:
			dataToWrite |= ODR_GYRO_833Hz;
			break;
		case 1660:
			dataToWrite |= ODR_GYRO_1660Hz;
			break;
		case 3330:
			dataToWrite |= ODR_GYRO_3330Hz;
			break;
		case 6660:
			dataToWrite |= ODR_GYRO_6660Hz;
			break;
		}
	}
	
  // Write the gyroscope imuSettings. 
	writeRegister(CTRL2_G, dataToWrite);

	return IMU_SUCCESS;
}

// Address: 0x1E , bit[2:0]: default value is: 0x00
// Checks if there is new accelerometer, gyro, or temperature data.
uint8_t LSM6DSO::listenDataReady(){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, STATUS_REG);
  
  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;
  else
    return regVal; 
}

// Address:0x12 CTRL3_C , bit[6] default value is: 0x00
// This function sets the BDU (Block Data Update) bit. Use when not employing
// the FIFO buffer.
bool LSM6DSO::setBlockDataUpdate(bool enable){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL3_C); 
  if( returnError != IMU_SUCCESS )
    return false;
    
  regVal &= 0xBF;
  regVal |= BDU_BLOCK_UPDATE;   

  returnError = writeRegister(CTRL3_C, regVal);  			
  if( returnError != IMU_SUCCESS )
    return false;
  else 
    return true;


}

// Address:0x0D , bit[7:0]: default value is: 0x00
// Sets whether the accelerometer, gyroscope, or FIFO trigger on hardware
// interrupt one. Error checking for the user's argument is tricky (could be a
// long list of "if not this and not this and not this" instead the function relies on the
// user to set the correct value. 
bool LSM6DSO::setInterruptOne(uint8_t setting) {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, INT1_CTRL);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= 0xFE; 
  regVal |= setting; 

  returnError = writeRegister(INT1_CTRL, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address:0x0D , bit[7:0]: default value is: 0x00
// Gets whether the accelerometer, gyroscope, or FIFO trigger on hardware
// interrupt one.
uint8_t LSM6DSO::getInterruptOne() {

  uint8_t regVal; 
  status_t returnError = readRegister(&regVal, INT1_CTRL);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return regVal;
}

// Address: 0x12, bit[5,4]: default value is: 0x00
// Configures the polarity of the hardware interrupts and whether they are
// push-pull or open-drain. 
bool LSM6DSO::configHardOutInt(uint8_t polarity, uint8_t pushOrDrain) {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL3_C);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= 0xCF;
  regVal |= polarity;
  regVal |= pushOrDrain;

  returnError = writeRegister(CTRL3_C, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}
// Address:0x0E , bit[7:0]: default value is: 0x00
// Sets whether the accelerometer, gyroscope, temperature sensor or FIFO trigger on hardware
// interrupt two. Error checking for the user's argument is tricky (could be a
// long list of "if not this and not this and not this" instead the function relies on the
// user to set the correct value. 
bool LSM6DSO::setInterruptTwo(uint8_t setting) {

  status_t returnError = writeRegister(INT2_CTRL, setting);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;

}

// Address:0x15 , bit[4]: default value is: 0x00
// Sets whether high performance mode is on for the acclerometer, by default it is ON.
bool LSM6DSO::setHighPerfAccel(bool enable){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL6_C);
  if( returnError != IMU_SUCCESS )
    return false; 

  if( enable )
    regVal |=  HIGH_PERF_ACC_ENABLE; 
  else
    regVal |=  HIGH_PERF_ACC_DISABLE; 

  returnError = writeRegister(CTRL6_C, regVal);
  if( returnError != IMU_SUCCESS )
    return false; 
  else
    return true;
}

// Address:0x16 , bit[7]: default value is: 0x00
// Sets whether high performance mode is on for the gyroscope, by default it is ON.
bool LSM6DSO::setHighPerfGyro(bool enable){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL7_G);
  if( returnError != IMU_SUCCESS )
    return false; 

  if( enable )
    regVal |=  HIGH_PERF_GYRO_ENABLE; 
  else
    regVal |=  HIGH_PERF_GYRO_DISABLE; 

  returnError = writeRegister(CTRL7_G, regVal);
  if( returnError != IMU_SUCCESS )
    return false; 
  else
    return true;
}

//****************************************************************************//
//
//  Accelerometer section
//
//****************************************************************************//

// Address: 0x10 , bit[4:3]: default value is: 0x00 (2g) 
// Sets the acceleration range of the accleromter portion of the IMU.
bool LSM6DSO::setAccelRange(uint8_t range) {

  if( range < 0  | range > 16)
    return false; 

  uint8_t regVal;
  uint8_t fullScale; 
  status_t returnError = readRegister(&regVal, CTRL1_XL);
  if( returnError != IMU_SUCCESS )
      return false;

  fullScale = getAccelFullScale();

  // Can't have 16g with XL_FS_MODE == 1
  if( fullScale == 1 && range == 16 )
    range = 8;

  regVal &= FS_XL_MASK;

  switch( range ) {
    case 2:
      regVal |= FS_XL_2g;
      break;
    case 4:
      regVal |= FS_XL_4g;
      break;
    case 8:
      regVal |= FS_XL_8g;
      break;
    case 16:
      regVal |= FS_XL_16g;
      break;
    default:
      break;
  }

  returnError = writeRegister(CTRL1_XL, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x10 , bit[4:3]: default value is: 0x00 (2g) 
// Gets the acceleration range of the accleromter portion of the IMU.
// The value is dependent on the full scale bit (see getAccelFullScale).
uint8_t LSM6DSO::getAccelRange(){

  uint8_t regVal;
  uint8_t fullScale;

  status_t returnError = readRegister(&regVal, CTRL1_XL);
  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;

  fullScale = getAccelFullScale();  
  regVal = (regVal & 0x0C) >> 2; 

  if( fullScale == 1 ){
    switch( regVal ){
      case 0: 
        return 2;
      case 1:
        return 2;
      case 2:
        return 4;
      case 3:
        return 8;
      default:
        return IMU_GENERIC_ERROR;
      }
    }
  else if( fullScale == 0 ){
    switch( regVal ){
      case 0: 
        return 2;
      case 1:
        return 16;
      case 2:
        return 4;
      case 3:
        return 8;
      default:
        return IMU_GENERIC_ERROR;
      }
  }
  else
    return IMU_GENERIC_ERROR;

}

// Address: 0x10, bit[7:4]: default value is: 0x00 (Power Down)
// Sets the output data rate of the accelerometer there-by enabling it. 
bool LSM6DSO::setAccelDataRate(uint16_t rate) {

  if( rate < 16  | rate > 6660) 
    return false; 

  uint8_t regVal;
  uint8_t highPerf;
  status_t returnError = readRegister(&regVal, CTRL1_XL);
  if( returnError != IMU_SUCCESS )
      return false;

  highPerf = getAccelHighPerf();

  // Can't have 1.6Hz and have high performance mode enabled.
  if( highPerf == 0 && rate == 16 ) 
    rate = 125;

  regVal &= ODR_XL_MASK;

  switch ( rate ) {
    case 0:
      regVal |= ODR_XL_DISABLE;
      break;
    case 16:
      regVal |= ODR_XL_1_6Hz;
      break;
    case 125:
      regVal |= ODR_XL_12_5Hz;
      break;
    case 26:
      regVal |= ODR_XL_26Hz;
      break;
    case 52:
      regVal |= ODR_XL_52Hz;
      break;
    case 104:
      regVal |= ODR_XL_104Hz;
      break;
    case 208:
      regVal |= ODR_XL_208Hz;
      break;
    case 416:
      regVal |= ODR_XL_416Hz;
      break;
    case 833:
      regVal |= ODR_XL_833Hz;
      break;
    case 1660:
      regVal |= ODR_XL_1660Hz;
      break;
    case 3330:
      regVal |= ODR_XL_3330Hz;
      break;
    case 6660:
      regVal |= ODR_XL_6660Hz;
      break;
    default:
      break;
  }

  returnError = writeRegister(CTRL1_XL, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x10, bit[7:4]: default value is: 0x00 (Power Down)
// Gets the output data rate of the accelerometer checking if high performance
// mode is enabled in which case the lowest possible data rate is 12.5Hz.
float LSM6DSO::getAccelDataRate(){

  uint8_t regVal;
  uint8_t highPerf;

  status_t returnError = readRegister(&regVal, CTRL1_XL);
  highPerf = getAccelHighPerf();

  if( returnError != IMU_SUCCESS )
    return static_cast<float>( IMU_GENERIC_ERROR );

   regVal &= ~ODR_XL_MASK; 

   switch( regVal ){ 
     case 0:
       return ODR_XL_DISABLE;
     case ODR_XL_1_6Hz: // Can't have 1.6 and high performance mode
       if( highPerf == 0 )
         return 12.5;
       return 1.6;
     case ODR_XL_12_5Hz:
       return 12.5;
     case ODR_XL_26Hz:
       return 26.0;
     case ODR_XL_52Hz:
       return 52.0;
     case ODR_XL_104Hz:
       return 104.0;
     case ODR_XL_208Hz:
       return 208.0;
     case ODR_XL_416Hz:
       return 416.0;
     case ODR_XL_833Hz:
       return 833.0;
     case ODR_XL_1660Hz:
       return 1660.0;
     case ODR_XL_3330Hz:
       return 3330.0;
     case ODR_XL_6660Hz:
       return 6660.0;
      default:
        return static_cast<float>(IMU_GENERIC_ERROR);
   }

}

// Address: 0x15, bit[4]: default value is: 0x00 (Enabled)
// Checks wheter high performance is enabled or disabled. 
uint8_t LSM6DSO::getAccelHighPerf(){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL6_C);

  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;
  else
    return ((regVal & 0x10) >> 4); 

}

// Address: 0x17, bit[2]: default value is: 0x00 
// Checks whether the acclerometer is using "old" full scale or "new", see
// datasheet for more information.
uint8_t LSM6DSO::getAccelFullScale(){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL8_XL);

  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;
  else
    return ((regVal & 0x02) >> 1); 
}

int16_t LSM6DSO::readRawAccelX() {

	int16_t output;
	status_t errorLevel = readRegisterInt16( &output, OUTX_L_A );
	if( errorLevel != IMU_SUCCESS )
	{
		if( errorLevel == IMU_ALL_ONES_WARNING )
			allOnesCounter++;
		else
			nonSuccessCounter++;
	}
	return output;
}

float LSM6DSO::readFloatAccelX() {
	float output = calcAccel(readRawAccelX());
	return output;
}

int16_t LSM6DSO::readRawAccelY()
{
	int16_t output;
	status_t errorLevel = readRegisterInt16( &output, OUTY_L_A );
	if( errorLevel != IMU_SUCCESS )
	{
		if( errorLevel == IMU_ALL_ONES_WARNING )
			allOnesCounter++;
		else
			nonSuccessCounter++;
	}
	return output;
}

float LSM6DSO::readFloatAccelY()
{
	float output = calcAccel(readRawAccelY());
	return output;
}

int16_t LSM6DSO::readRawAccelZ()
{
	int16_t output;
	status_t errorLevel = readRegisterInt16( &output, OUTZ_L_A );
	if( errorLevel != IMU_SUCCESS )
	{
		if( errorLevel == IMU_ALL_ONES_WARNING )
			allOnesCounter++;
		else
			nonSuccessCounter++;
	}
	return output;
}

float LSM6DSO::readFloatAccelZ()
{
	float output = calcAccel(readRawAccelZ());
	return output;
}

float LSM6DSO::calcAccel( int16_t input )
{
  uint8_t accelRange; 
  uint8_t scale;
  float output;

  readRegister(&accelRange, CTRL1_XL);
  scale = (accelRange >> 1) & 0x01;
  accelRange = (accelRange >> 2) & (0x03);  
  
  if( scale == 0 ) {
    switch( accelRange ){
      case 0:// Register value 0: 2g
        output = (static_cast<float>(input) * (.061)) / 1000;
        break;
      case 1: //Register value 1 : 16g
        output = (static_cast<float>(input) * (.488)) / 1000;
        break;
      case 2: //Register value 2 : 4g
        output = (static_cast<float>(input) * (.122)) / 1000;
        break;
      case 3://Register value 3: 8g
        output = (static_cast<float>(input) * (.244)) / 1000;
        break;
    }
  }

  if( scale == 1 ){
    switch( accelRange ){
      case 0: //Register value 0: 2g
        output = (static_cast<float>(input) * (0.061)) / 1000;
        break;
      case 1://Register value 1: 2g
        output = (static_cast<float>(input) * (0.061)) / 1000;
        break;
      case 2://Register value 2: 4g
        output = (static_cast<float>(input) * (.122)) / 1000;
        break;
      case 3://Register value 3: 8g
        output = (static_cast<float>(input) * (.244)) / 1000;
        break;
    }
  }

	return output;
}

//****************************************************************************//
//
//  Gyroscope section
//
//****************************************************************************//

// Address:CTRL2_G , bit[7:4]: default value is: 0x00.
// Sets the gyro's output data rate thereby enabling it.  
bool LSM6DSO::setGyroDataRate(uint16_t rate) {

  if( rate < 0 | rate > 6660 ) 
    return false; 

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL2_G);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= ODR_GYRO_MASK;

  switch( rate ) {
    case 0:
      regVal |= ODR_GYRO_DISABLE;
      break;
    case 125:
      regVal |= ODR_GYRO_12_5Hz;
      break;
    case 26:
      regVal |= ODR_GYRO_26Hz;
      break;
    case 52:
      regVal |= ODR_GYRO_52Hz;
      break;
    case 104:
      regVal |= ODR_GYRO_104Hz;
      break;
    case 208:
      regVal |= ODR_GYRO_208Hz;
      break;
    case 416:
      regVal |= ODR_GYRO_416Hz;
      break;
    case 833:
      regVal |= ODR_GYRO_833Hz;
      break;
    case 1660:
      regVal |= ODR_GYRO_1660Hz;
      break;
    case 3330:
      regVal |= ODR_GYRO_3330Hz;
      break;
    case 6660:
      regVal |= ODR_GYRO_6660Hz;
      break;
    default:
      break;
  }

  returnError = writeRegister(CTRL2_G, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address:CTRL2_G , bit[7:4]: default value is:0x00 
// Gets the gyro's data rate. A data rate of 0, implies that the gyro portion
// of the IMU is disabled. 
float LSM6DSO::getGyroDataRate(){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL2_G);

  if( returnError != IMU_SUCCESS )
    return static_cast<float>(IMU_GENERIC_ERROR);

  regVal &= ~ODR_GYRO_MASK;

  switch( regVal ){
    case ODR_GYRO_DISABLE:
      return 0.0;
    case ODR_GYRO_12_5Hz:
      return 12.5;
    case ODR_GYRO_26Hz:
      return 26.5;
    case ODR_GYRO_52Hz:
      return 52.0;
    case ODR_GYRO_104Hz:
      return 104.0;
    case ODR_GYRO_208Hz:
      return 208.0;
    case ODR_GYRO_416Hz:
      return 416.0;
    case ODR_GYRO_833Hz:
      return 833.0;
    case ODR_GYRO_1660Hz:
      return 1660.0;
    case ODR_GYRO_3330Hz:
      return 3330.0;
    case ODR_GYRO_6660Hz:
      return 6660.0;
    default:
      return static_cast<float>(IMU_GENERIC_ERROR);
  }

}

// Address: 0x11, bit[3:0]: default value is: 0x00
// Sets the gyroscope's range.
bool LSM6DSO::setGyroRange(uint16_t range) {

  if( range < 125| range > 2000)
    return false;

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL2_G);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= FS_G_MASK;

  switch( range ){
    case 125:
      regVal |= FS_G_125dps;
      break;
    case 250:
      regVal |= FS_G_250dps;
      break;
    case 500:
      regVal |= FS_G_500dps;
      break;
    case 1000:
      regVal |= FS_G_1000dps;
      break;
    case 2000:
      regVal |= FS_G_2000dps;
      break;
  }

  returnError = writeRegister(CTRL2_G, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x11, bit[3:0]: default value is: 0x00
// Gets the gyroscope's range.
uint16_t LSM6DSO::getGyroRange(){

  uint8_t regVal;

  status_t returnError = readRegister(&regVal, CTRL2_G);
  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;

  regVal &= ~FS_G_MASK;
  
  switch( regVal ){
    case FS_G_125dps:
      return 125;
    case FS_G_250dps:
      return 250;
    case FS_G_500dps:
      return 500;
    case FS_G_1000dps:
      return 1000;
    case FS_G_2000dps:
      return 2000;
    default:
      return IMU_GENERIC_ERROR;
  }
}

int16_t LSM6DSO::readRawGyroX() {

	int16_t output;
	status_t errorLevel = readRegisterInt16( &output, OUTX_L_G );

	if( errorLevel != IMU_SUCCESS ) {
		if( errorLevel == IMU_ALL_ONES_WARNING )
			allOnesCounter++;
		else
			nonSuccessCounter++;
	}

	return output;
}

float LSM6DSO::readFloatGyroX() {

	float output = calcGyro(readRawGyroX());
	return output;
}

int16_t LSM6DSO::readRawGyroY() {

	int16_t output;
	status_t errorLevel = readRegisterInt16( &output, OUTY_L_G );

	if( errorLevel != IMU_SUCCESS ) {
		if( errorLevel == IMU_ALL_ONES_WARNING )
			allOnesCounter++;
		else
			nonSuccessCounter++;
	}

	return output;
}

float LSM6DSO::readFloatGyroY() {
  
	float output = calcGyro(readRawGyroY());
	return output;
}

int16_t LSM6DSO::readRawGyroZ() {

	int16_t output;
	status_t errorLevel = readRegisterInt16( &output, OUTZ_L_G );

	if( errorLevel != IMU_SUCCESS ) {
		if( errorLevel == IMU_ALL_ONES_WARNING )
			allOnesCounter++;
		else
			nonSuccessCounter++;
	}

	return output;
}

float LSM6DSO::readFloatGyroZ() {

	float output = calcGyro(readRawGyroZ());
	return output;

}

float LSM6DSO::calcGyro( int16_t input ) {

	uint8_t gyroRange;  
  uint8_t fullScale;
  float output; 

  readRegister(&gyroRange, CTRL2_G) ;
  fullScale = (gyroRange >> 1) & 0x01; 
  gyroRange = (gyroRange >> 2) & 0x03; 

  if( fullScale )
    output = (static_cast<float>(input) * 4.375)/1000;
  else {
    switch( gyroRange ){
      case 0:
        output = (static_cast<float>(input) * 8.75)/1000;
        break;
      case 1:
        output = (static_cast<float>(input) * 17.50)/1000;
        break;
      case 2:
        output = (static_cast<float>(input) * 35)/1000;
        break;
      case 3:
        output = (static_cast<float>(input) * 70)/1000;
        break;
    }
  }

  return output;
}

//****************************************************************************//
//
//  Temperature section
//
//****************************************************************************//
int16_t LSM6DSO::readRawTemp()
{
	int16_t output;
	readRegisterInt16( &output, OUT_TEMP_L );
	return output;
}  

float LSM6DSO::readTempC()
{
	int16_t temp = readRawTemp();
  return calcTemp(temp, false);

}

float LSM6DSO::readTempF()
{
  float temp = readRawTemp();
	return calcTemp(temp, true);

}

float LSM6DSO::calcTemp( int16_t input, bool isFarenheit )
{
  float output = (static_cast<float>(input) / 256.0f);
  switch (isFarenheit)
  {
    case true:
      return (output * 9.0f / 5.0f) + 32.0f;
    case false:
      return 25.0f + output;
  }

}

//****************************************************************************//
//
//  FIFO section
//
//****************************************************************************//

void LSM6DSO::fifoBeginSettings() {

	//Split and mask the threshold
	uint8_t thresholdLByte = (imuSettings.fifoThreshold & 0x007F) >> 1;
	uint8_t thresholdHByte = (imuSettings.fifoThreshold & 0x00F0) >> 7;

	//CONFIGURE FIFO_CTRL4
	uint8_t tempFIFO_CTRL4;
  readRegister(&tempFIFO_CTRL4, FIFO_CTRL4);
  // Clear fifoMode bits
  tempFIFO_CTRL4 &= 0xF8;
  // Merge bits
  tempFIFO_CTRL4 |= imuSettings.fifoModeWord;
	if (imuSettings.gyroFifoEnabled == 1 | imuSettings.accelFifoEnabled == 1)
	{
		//Decimation is calculated as max rate between accel and gyro
    //Clear decimation bits
    tempFIFO_CTRL4 &= 0x3F; 
    // Merge bits
		tempFIFO_CTRL4 |= (imuSettings.gyroAccelDecimation << 6);
  }

	//Write the data
	writeRegister(FIFO_CTRL1, thresholdLByte);
  uint8_t tempVal;
  tempVal = readRegister(&tempVal, FIFO_CTRL2);
  // Mask threshold bytes
  tempVal &= 0xFE;
  // Merge bytes
  tempVal |= thresholdHByte; 
	writeRegister(FIFO_CTRL2, tempVal);

	writeRegister(FIFO_CTRL4, tempFIFO_CTRL4);

}

// Address:0x0A , bit[2:0]: default value is: 0x00 (disabled).
// Sets the fifo mode. 
bool LSM6DSO::setFifoMode(uint8_t mode) {

  if( mode < 0 | mode > 7)
    return false;

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL4);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= FIFO_MODE_MASK;
  regVal |= mode; 

  returnError = writeRegister(FIFO_CTRL4, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address:0x0A , bit[2:0]: default value is: 0x00 (disabled).
// Gets the fifo mode. 
uint8_t LSM6DSO::getFifoMode(){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL4);
  if( returnError != IMU_SUCCESS )
    return returnError;
  else
    return (regVal & ~FIFO_MODE_MASK); 
}

// Address:0x07 and 0x08 , bit[7:0] bit[0]: default value is: 0x000
// This sets the number of bytes that the FIFO can hold. Maximum possible value
// is 511
bool LSM6DSO::setFifoDepth(uint16_t depth) {

  if( depth < 0 | depth > 511 )
    return false;

  uint8_t dataToWrite[2];
  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL2);

  regVal &= 0x01; 
  dataToWrite[0] = depth & 0x00FF; // full byte
  dataToWrite[1] = (depth & 0x0100) >> 8; //one bit
  dataToWrite[1] |= regVal;// add the contents from the read 

    
  returnError = writeMultipleRegisters(dataToWrite, FIFO_CTRL1, 2);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address:0x07 and 0x08 , bit[7:0] bit[0]: default value is: 0x000
// This function gets the number of bytes that the FIFO can hold.  
uint16_t LSM6DSO::getFifoDepth(){

  uint8_t regVal[2];
  uint16_t waterMark;
  status_t returnError = readMultipleRegisters(regVal, FIFO_CTRL1, 2);
  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;
  
  waterMark = static_cast<uint16_t>(regVal[1]) << 8 | regVal[0];
  return waterMark; 
}

// Address: 0x07 , bit[3:0]: default value is: 0x00
// Sets the accelerometer's batch data rate for the FIFO. 
bool LSM6DSO::setAccelBatchDataRate(uint16_t rate) {

  if( rate < 0 | rate > 1660 )
    return false;

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL3);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= FIFO_BDR_ACC_MASK;

  switch( rate ){
    case 0:
      regVal |= FIFO_BDR_ACC_NOT_BATCHED;
      break;
    case 16:
      regVal |= FIFO_BDR_ACC_1_6Hz;
      break;
    case 125:
      regVal |= FIFO_BDR_ACC_12_5Hz;
      break;
    case 52:
      regVal |= FIFO_BDR_ACC_52Hz;
      break;
    case 104:
      regVal |= FIFO_BDR_ACC_104Hz;
      break;
    case 208:
      regVal |= FIFO_BDR_ACC_208Hz;
      break;
    case 417:
      regVal |= FIFO_BDR_ACC_417Hz;
      break;
    case 833:
      regVal |= FIFO_BDR_ACC_833Hz;
      break;
    case 1667:
      regVal |= FIFO_BDR_ACC_1667Hz;
      break;
    case 3333:
      regVal |= FIFO_BDR_ACC_3333Hz;
      break;
    case 6667:
      regVal |= FIFO_BDR_ACC_6667Hz;
      break;
    default:
      FIFO_BDR_ACC_NOT_BATCHED;
  }

  returnError = writeRegister(FIFO_CTRL3, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x07 , bit[3:0]: default value is: 0x00
// Gets the accelerometer's batch data rate for the FIFO. 
float LSM6DSO::getAccelBatchDataRate() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL3);
  if( returnError != IMU_SUCCESS )
      return static_cast<float>(IMU_GENERIC_ERROR);

  regVal &= ~FIFO_BDR_ACC_MASK;

  switch( regVal ){
    case FIFO_BDR_ACC_NOT_BATCHED:
      return 0.0;
    case FIFO_BDR_ACC_1_6Hz:
      return 1.6;
    case FIFO_BDR_ACC_12_5Hz:
      return 12.5;
    case FIFO_BDR_ACC_52Hz:
      return 52.0;
    case FIFO_BDR_ACC_104Hz:
      return 104.0;
    case FIFO_BDR_ACC_208Hz:
      return 208.0;
    case FIFO_BDR_ACC_417Hz:
      return 417.0;
    case FIFO_BDR_ACC_833Hz:
      return 833.0;
    case FIFO_BDR_ACC_1667Hz:
      return 1667.0;
    case FIFO_BDR_ACC_3333Hz:
      return 3333.0;
    case FIFO_BDR_ACC_6667Hz:
      return 6667.0;
    default:
      return static_cast<float>(IMU_GENERIC_ERROR);
  }

}

// Address: 0x07 , bit[7:4]: default value is: 0x00
// Sets the gyroscope's batch data rate for the FIFO. 
bool LSM6DSO::setGyroBatchDataRate(uint16_t rate) {

  if( rate < 0 | rate > 6667 )
    return false; 
  
  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL3);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= FIFO_BDR_GYRO_MASK;

  switch( rate ){
    case 0:
      regVal |= FIFO_BDR_GYRO_NOT_BATCHED;
      break;
    case 65:
      regVal |= FIFO_BDR_GYRO_6_5Hz;
      break;
    case 125:
      regVal |= FIFO_BDR_GYRO_12_5Hz;
      break;
    case 52:
      regVal |= FIFO_BDR_GYRO_52Hz;
      break;
    case 104:
      regVal |= FIFO_BDR_GYRO_104Hz;
      break;
    case 208:
      regVal |= FIFO_BDR_GYRO_208Hz;
      break;
    case 417:
      regVal |= FIFO_BDR_GYRO_417Hz;
      break;
    case 833:
      regVal |= FIFO_BDR_GYRO_833Hz;
      break;
    case 1667:
      regVal |= FIFO_BDR_GYRO_1667Hz;
      break;
    case 3333:
      regVal |= FIFO_BDR_GYRO_3333Hz;
      break;
    case 6667:
      regVal |= FIFO_BDR_GYRO_6667Hz;
      break;
    default:
      FIFO_BDR_GYRO_NOT_BATCHED;
  }

  returnError = writeRegister(FIFO_CTRL3, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x07 , bit[7:4]: default value is: 0x00
// Gets the gyroscope's batch data rate for the FIFO. 
float LSM6DSO::getGyroBatchDataRate() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, FIFO_CTRL3);
  if( returnError != IMU_SUCCESS )
      return static_cast<float>(IMU_GENERIC_ERROR);

  regVal &= ~FIFO_BDR_GYRO_MASK;

  switch( regVal ){
    case FIFO_BDR_GYRO_NOT_BATCHED:
      return 0.0;
    case FIFO_BDR_GYRO_6_5Hz:
      return 6.5;
    case FIFO_BDR_GYRO_12_5Hz:
      return 12.5;
    case FIFO_BDR_GYRO_52Hz:
      return 52.0;
    case FIFO_BDR_GYRO_104Hz:
      return 104.0;
    case FIFO_BDR_GYRO_208Hz:
      return 208.0;
    case FIFO_BDR_GYRO_417Hz:
      return 417.0;
    case FIFO_BDR_GYRO_833Hz:
      return 833.0;
    case FIFO_BDR_GYRO_1667Hz:
      return 1667.0;
    case FIFO_BDR_GYRO_3333Hz:
      return 3333.0;
    case FIFO_BDR_GYRO_6667Hz:
      return 6667.0;
    default:
      return static_cast<float>(IMU_GENERIC_ERROR);
  }

}

void LSM6DSO::fifoClear() {
	//Drain the fifo data and dump it
  uint8_t currentMode = getFifoMode();

  // This physically cuts power to the FIFO macro inside the chip and resets \
  // read/write pointers to zero.
  setFifoMode(FIFO_MODE_DISABLED); 

  // Restore the previous FIFO mode to resume collecting fresh data
  setFifoMode(currentMode);
}

fifoData LSM6DSO::fifoRead() {
  fifoData tempFifoData; 
  uint8_t rawData[7]; // Array to hold 1 Tag byte + 6 Data bytes

  // Burst read exactly 7 bytes starting at the TAG register.
  // This GUARANTEES the FIFO pointer advances, preventing FIFO jam
  status_t returnError = readMultipleRegisters(rawData, FIFO_DATA_OUT_TAG, 7);

  if( returnError != IMU_SUCCESS ){
    tempFifoData.fifoTag = IMU_GENERIC_ERROR;
    return tempFifoData;
  }

  uint8_t tempTagByte = (rawData[0] >> 3) & 0x1F;
  tempFifoData.fifoTag = tempTagByte;

  // Reconstruct the 16-bit payload integers
  int16_t xData = (int16_t)(rawData[1] | (rawData[2] << 8));
  int16_t yData = (int16_t)(rawData[3] | (rawData[4] << 8));
  int16_t zData = (int16_t)(rawData[5] | (rawData[6] << 8));

  // Route the data based on the tag using a fast switch statement
  switch (tempTagByte)
  {
    
    case TAG_ACCEL_NC:
      tempFifoData.xAccel = calcAccel(xData);
      tempFifoData.yAccel = calcAccel(yData); 
      tempFifoData.zAccel = calcAccel(zData);
      break;

    case TAG_GYRO_NC:
      tempFifoData.xGyro = calcGyro(xData);
      tempFifoData.yGyro = calcGyro(yData); 
      tempFifoData.zGyro = calcGyro(zData);
      break;

    case TAG_TEMPERATURE:
      // Temperature is only stored in the X-axis bytes
      tempFifoData.temperatureC = calcTemp(xData, false);
      tempFifoData.temperatureF = calcTemp(xData, true);
      break;

#ifdef ENABLE_SENSOR_HUB_FEATURE
    case TAG_SENSOR_HUB_0:
      for(int i = 0; i < 6; i++) {
        tempFifoData.extData[i] = rawData[i + 1];
      }
      break;

    case TAG_SENSOR_HUB_1:
      for(int i = 0; i < 6; i++) {
        tempFifoData.extData[i] = rawData[i + 1];
      }
      break;

    case TAG_SENSOR_HUB_2:
      for(int i = 0; i < 6; i++) {
        tempFifoData.extData[i] = rawData[i + 1];
      }
      break;

    case TAG_SENSOR_HUB_3:
      for(int i = 0; i < 6; i++) {
        tempFifoData.extData[i + 18] = rawData[i + 1];
      }
      break;
#endif

    // -- COMPRESSED DATA TAGS --
    case TAG_ACCEL_NC_T_1:
    case TAG_ACCEL_NC_T_2:
    case TAG_ACCEL_2xC:
    case TAG_ACCEL_3xC:
    case TAG_GYRO_NC_T_1:
    case TAG_GYRO_NC_T_2:
    case TAG_GYRO_2xC:
    case TAG_GYRO_3xC:
      // We read the 7 bytes, so the FIFO isn't jammed! 
      // However, decompressing this requires keeping state history.
      // For now, we safely ignore it and let the user handle the tag if needed.
      break;

    default:
      // Unhandled tags (Step counter, timestamps, etc.)
      // Safely ignored because the 7-byte burst read already flushed it from the FIFO!
      break;
  }

  return tempFifoData;
}

uint16_t LSM6DSO::getFifoStatus() {

	uint8_t regVal;
	int16_t numBytes;

	readRegisterInt16(&numBytes, FIFO_STATUS1);
	numBytes &= 0x03FF;

	return numBytes;  

}

void LSM6DSO::fifoEnd() {
	// turn off the fifo
	writeRegister(FIFO_STATUS1, 0x00);  //Disable
}

// Address: 0x04 , bit[3]: default value is: 0x00 (disabled)
// Enables the pedometer functionality of the IMU. 
bool LSM6DSO::enablePedometer(bool enable) {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, EMB_FUNC_EN_A);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= PEDO_MASK; 
  regVal |= enable; 

  returnError = writeRegister(EMB_FUNC_EN_A, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x04 , bit[3]: default value is: 0x00
// Checks the state of the pedometer.
uint8_t LSM6DSO::getPedometer() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, EMB_FUNC_EN_A);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= ~PEDO_MASK; 
  if( regVal == PEDO_ENABLED )
    return true; 
  else
    return false;
}

// Address: 0x62 and 0x63 , bit[7:0]
// Gets the amount of steps taken.
uint8_t LSM6DSO::getSteps(){

  int16_t steps;
  status_t returnError = readRegisterInt16(&steps, STEP_COUNTER_L);
  if( returnError != IMU_SUCCESS )
    return returnError;
  else
    return steps;
  
}

// Address:0x64 , bit[8]: default value is: 0x00 
// Resets the number of steps held in the STEP COUNTER registers.
bool LSM6DSO::resetSteps() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, EMB_FUNC_SRC);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal |= PEDO_RST_STEP_ENABLED;

  returnError = writeRegister(EMB_FUNC_SRC, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x56 and 0x58, bit[3:1] and bit[7]: default value is: 0x00
// Enables the single tap interrupts, as well as the direction that initiates
// the interrupt: X, Y, Z, or some combination of all three.  
bool LSM6DSO::enableTap(bool enable, bool xEnable, bool yEnable, bool zEnable) {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_CFG2);
  if( returnError != IMU_SUCCESS )
      return false;
  
  regVal &= INTERRUPTS_MASK; 
  if( enable )
    regVal |= INTERRUPTS_ENABLED;
  else
    regVal |= INTERRUPTS_DISABLED;

  returnError = writeRegister(regVal, TAP_CFG2);
  if( returnError != IMU_SUCCESS )
      return false;

  returnError = readRegister(&regVal, TAP_CFG0);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= TAP_INTERRUPT_MASK;

  if( xEnable )
    regVal |= TAP_X_EN_ENABLED; 
  else
    regVal |= TAP_X_EN_DISABLED; 

  if( yEnable )
    regVal |= TAP_Y_EN_ENABLED; 
  else
    regVal |= TAP_X_EN_DISABLED; 

  if( zEnable )
    regVal |= TAP_Z_EN_ENABLED; 
  else
    regVal |= TAP_X_EN_DISABLED; 

  returnError = writeRegister(TAP_CFG0, regVal);
  if( returnError != IMU_SUCCESS )
    return false;
  else
    return true;
}

// Address: 0x57, bit[7:5]: default value is: 0x00
// Sets the direction priority for tap detection e.g. an X direction tap is
// prioritized over a Y-direction tap etc. 
bool LSM6DSO::setTapDirPrior(uint8_t prior) {
  
  if(  prior < 0 | prior > 0x08 )
    return false;

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_CFG1);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= TAP_PRIORITY_MASK;

  switch( prior ){
    case TAP_PRIORITY_XYZ:
      regVal |= TAP_PRIORITY_XYZ;
      break;
    case TAP_PRIORITY_YXZ:
      regVal |= TAP_PRIORITY_YXZ;
      break;
    case TAP_PRIORITY_XZY:
      regVal |= TAP_PRIORITY_XZY;
      break;
    case TAP_PRIORITY_ZYX:
      regVal |= TAP_PRIORITY_ZYX;
      break;
    case TAP_PRIORITY_YZX:
      regVal |= TAP_PRIORITY_YZX;
      break;
    case TAP_PRIORITY_ZXY:
      regVal |= TAP_PRIORITY_ZXY;
      break;
    default:
      break;
  }

  returnError = writeRegister(TAP_CFG1, regVal);
  if( returnError != IMU_SUCCESS )
    return false;
  else
    return true;
}

// Address: 0x57, bit[7:5]: default value is: 0x00
// Sets the direction priority for tap detection e.g. an X direction tap is
// prioritized over a Y-direction tap etc. 
uint8_t LSM6DSO::getTapDirPrior(){

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_CFG2);
  if( returnError != IMU_SUCCESS )
    return IMU_GENERIC_ERROR;
  else
    return (regVal & ~TAP_PRIORITY_MASK); 
}

// Address: 0x56, bit[7,0]: default value is: 0x00 
// Sets the configuration that clears the tap interrupt upon reading the
// interrupt. 
bool LSM6DSO::setTapClearOnRead(bool enable) {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_CFG0);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= 0x7E;

  if( enable ) { 
    regVal |= LIR_ENABLED;
    regVal |= INT_CLR_ON_READ_IMMEDIATE;
  }

  regVal |= 0x08; // remove- brute force

  returnError = writeRegister(TAP_CFG0, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
    return true;

}

// Address: 0x56, bit[7,0]: default value is: 0x00
// Gets the configuration that clears the tap interrupt upon reading the
// interrupt. 
uint8_t LSM6DSO::getTapClearOnRead() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_CFG0);
  if( returnError != IMU_SUCCESS )
      return IMU_GENERIC_ERROR;
  else
    return regVal &= ~0x7E;

}

// Address:0x64 , bit[6]: default value is: 0x00
// Checks if a step has been detected.
bool LSM6DSO::listenStep() {

  uint8_t regVal;
  readRegister(&regVal, EMB_FUNC_SRC);
  regVal &= ~STEP_DETECED_MASK;

  if( regVal )
      return true;
  else
      return false;
}

// Address: 0x5E , bit[7:0]: default value is: 0x00
// Routes the given interrupt to hardware pin one. 
bool LSM6DSO::routeHardInterOne(uint8_t interrupt) {

  if( interrupt < 0 | interrupt > 0x80 )
    return false; 

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, MD1_CFG);

  regVal &= ~interrupt; //Preserve all but the one to set
  regVal |= interrupt; 
  regVal = INT1_SINGLE_TAP_ENABLED;// remove

  returnError = writeRegister(MD1_CFG, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x5F , bit[7:0]: default value is: 0x00
// Routes the given interrupt to hardware pin two. 
bool LSM6DSO::routeHardInterTwo(uint8_t interrupt) {

  if( interrupt < 0 | interrupt > 0x80 )
    return false; 

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, MD2_CFG);

  regVal &= ~interrupt; //Preserve all but the one to set
  regVal |= interrupt; 

  returnError = writeRegister(MD2_CFG, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x12 , bit[4]: default value is: 0x01
// Sets register iteration when making multiple reads.
bool LSM6DSO::setIncrement(bool enable) {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, CTRL3_C);
  if( returnError != IMU_SUCCESS )
      return false;

  regVal &= 0xFD;
  regVal |= IF_INC_ENABLED;

  returnError = writeRegister(CTRL3_C, regVal);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

bool LSM6DSO::softwareReset(){

  status_t returnError = writeRegister(SW_RESET_DEVICE, CTRL3_C);
  if( returnError != IMU_SUCCESS )
    return false;
  else
    return true; 
}

// Address:0x1A , bit[7:0]: default value is: 0x00
// This function clears the given interrupt upon reading it from the register.  
uint8_t LSM6DSO::clearAllInt() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, ALL_INT_SRC);
  if( returnError != IMU_SUCCESS )
      return returnError;
  else
      return regVal;
}

// Address:0x1C , bit[7:0]: default value is: 0x00
// This function clears the given interrupt upon reading it from the register.  
uint8_t LSM6DSO::clearTapInt() {

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_SRC);
  if( returnError != IMU_SUCCESS )
      return returnError;
  else
      return regVal;
}

// Address: 0x57, bit[4:0]: default value is: 0x00
// Sets the threshold for x-axis tap recognintion.
bool LSM6DSO::setXThreshold(uint8_t thresh) {

  if( thresh < 0 | thresh > 31 )
    return false;

  uint8_t regVal;
  status_t returnError = readRegister(&regVal, TAP_CFG1);
  regVal &= 0xE0;

  regVal |= thresh;
  returnError = writeRegister(TAP_CFG1, thresh);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}

// Address: 0x5A, bit[7:0]: default value is: 0x00
// Sets the various tap configurations. This is a broad function that just
// writes the entier register. 
bool LSM6DSO::configureTap(uint8_t settings) {

  uint8_t regVal;

  status_t returnError =  writeRegister(INT_DUR2, settings);
  if( returnError != IMU_SUCCESS )
      return false;
  else
      return true;
}
