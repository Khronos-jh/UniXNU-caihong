// SPDX-License-Identifier: BSD-2-Clause-Patent
// Minimal ABI-verified kernel declarations for IOHIDEventService & IOHIDEvent
// matching macOS 27.3 (26C5035r) com.apple.iokit.IOHIDFamily.
// Every vtable slot & PAC diversity tag is verified at build time against
// scripts/hid-event-service-26C5035r.json by scripts/pad_touch_hid_build.py.
#pragma once

#include <IOKit/IOService.h>
#include <IOKit/graphics/IOGraphicsTypes.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSObject.h>
#include <libkern/c++/OSString.h>
#include <stdint.h>

class OSAction;

class IOHIDEvent : public OSObject {
public:
    static IOHIDEvent *temperatureEvent(uint64_t timeStamp, IOFixed temperature, IOOptionBits options = 0);
    static IOHIDEvent *powerEvent(uint64_t timeStamp, int64_t measurement, uint32_t type,
                                  uint32_t subType = 0, IOOptionBits options = 0);
    void setFixedValue(uint32_t field, IOFixed value, IOOptionBits options = 0);
};

typedef uint32_t IOHIDEventType;
typedef void (*IOHIDEventServiceAction)(OSObject *target, OSObject *sender, void *context,
                                        OSObject *event, uint32_t options);

class IOHIDEventService : public IOService {
    OSDeclareDefaultStructors(IOHIDEventService)
protected:
    // Exact padding so sizeof(IOHIDEventService) == 0xc8 (200 bytes) matching 26C5035r IOHIDFamily.
    uint8_t _hidEventServiceReserved[0xc8 - sizeof(IOService)];
public:
    kern_return_t Dispatch(const IORPC rpc) override;
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn setProperties(OSObject *properties) override;
    void close(IOService *forClient, IOOptionBits options = 0) override;
    bool handleOpen(IOService *forClient, IOOptionBits options, void *arg) override;
    void handleClose(IOService *forClient, IOOptionBits options) override;
    bool handleIsOpen(const IOService *forClient) const override;
    bool matchPropertyTable(OSDictionary *table, SInt32 *score) override;
    IOReturn message(UInt32 type, IOService *provider, void *argument = nullptr) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;

    // Slots 272..325 (exact order & signatures verified against 26C5035r IOHIDEventService vtable)
    virtual bool handleStart(IOService *provider);                                                              // 272
    virtual void handleStop(IOService *provider);                                                               // 273
    virtual OSString *getTransport();                                                                           // 274
    virtual UInt32 getLocationID();                                                                             // 275
    virtual UInt32 getVendorID();                                                                               // 276
    virtual UInt32 getVendorIDSource();                                                                         // 277
    virtual UInt32 getProductID();                                                                              // 278
    virtual UInt32 getVersion();                                                                                // 279
    virtual UInt32 getCountryCode();                                                                            // 280
    virtual OSString *getManufacturer();                                                                        // 281
    virtual OSString *getProduct();                                                                             // 282
    virtual OSString *getSerialNumber();                                                                        // 283
    virtual OSArray *getReportElements();                                                                       // 284
    virtual void setElementValue(UInt32 usagePage, UInt32 usage, UInt32 value);                                 // 285
    virtual UInt32 getElementValue(UInt32 usagePage, UInt32 usage);                                             // 286
    virtual void dispatchKeyboardEvent(uint64_t ts, UInt32 usagePage, UInt32 usage, UInt32 value, IOOptionBits options); // 287
    virtual void dispatchRelativePointerEvent(uint64_t ts, SInt32 dx, SInt32 dy, UInt32 buttonState, IOOptionBits options); // 288
    virtual void dispatchAbsolutePointerEvent(uint64_t ts, SInt32 x, SInt32 y, IOGBounds *bounds, UInt32 buttonState, bool inRange, SInt32 tipPressure, SInt32 tipPressureMin, SInt32 tipPressureMax, IOOptionBits options); // 289
    virtual void dispatchScrollWheelEvent(uint64_t ts, SInt32 dy, SInt32 dx, SInt32 dz, IOOptionBits options);  // 290
    virtual void dispatchTabletPointerEvent(uint64_t ts, UInt32 transducerID, SInt32 x, SInt32 y, SInt32 z, IOGBounds *bounds, UInt32 buttonState, SInt32 tipPressure, SInt32 tipPressureMin, SInt32 tipPressureMax, SInt32 barrelPressure, SInt32 barrelPressureMin, SInt32 barrelPressureMax, SInt32 tiltX, SInt32 tiltY, UInt32 twist, IOOptionBits options); // 291
    virtual void dispatchTabletProximityEvent(uint64_t ts, UInt32 transducerID, bool inRange, bool invert, UInt32 vendorTransducerUniqueID, UInt32 vendorTransducerSerialNumber, IOOptionBits options); // 292
    virtual void setSystemProperties(OSDictionary *properties);                                                 // 293
    virtual OSArray *getDeviceUsagePairs();                                                                     // 294
    virtual UInt32 getReportInterval();                                                                         // 295
    virtual void dispatchMultiAxisPointerEvent(uint64_t ts, UInt32 buttonState, SInt32 x, SInt32 y, SInt32 z, SInt32 rX, SInt32 rY, SInt32 rZ, IOOptionBits options); // 296
    virtual void dispatchDigitizerEvent(uint64_t ts, UInt32 transducerID, UInt32 type, bool inRange, UInt32 buttonState, SInt32 x, SInt32 y, SInt32 z, SInt32 tipPressure, SInt32 auxPressure, SInt32 twist, IOOptionBits options); // 297
    virtual void dispatchDigitizerEventWithTiltOrientation(uint64_t ts, UInt32 transducerID, UInt32 type, bool inRange, UInt32 buttonState, SInt32 x, SInt32 y, SInt32 z, SInt32 tipPressure, SInt32 auxPressure, SInt32 twist, SInt32 tiltX, SInt32 tiltY, IOOptionBits options); // 298
    virtual void dispatchDigitizerEventWithPolarOrientation(uint64_t ts, UInt32 transducerID, UInt32 type, bool inRange, UInt32 buttonState, SInt32 x, SInt32 y, SInt32 z, SInt32 tipPressure, SInt32 auxPressure, SInt32 twist, SInt32 altitude, SInt32 azimuth, IOOptionBits options); // 299
    virtual void dispatchUnicodeEvent(uint64_t ts, UInt8 *payload, UInt32 length, UInt32 quality, SInt32 encoding, IOOptionBits options); // 300
    virtual bool open(IOService *client, IOOptionBits options, void *context, IOHIDEventServiceAction action);  // 301
    virtual void dispatchEvent(IOHIDEvent *event, IOOptionBits options = 0);                                    // 302
    virtual UInt32 getPrimaryUsagePage();                                                                       // 303
    virtual UInt32 getPrimaryUsage();                                                                           // 304
    virtual IOHIDEvent *copyEvent(IOHIDEventType type, IOHIDEvent *matching = nullptr, IOOptionBits options = 0); // 305
    virtual void dispatchStandardGameControllerEvent(uint64_t ts, SInt32 dpadUp, SInt32 dpadDown, SInt32 dpadLeft, SInt32 dpadRight, SInt32 faceX, SInt32 faceY, SInt32 faceA, SInt32 faceB, SInt32 lShoulder, SInt32 rShoulder, IOOptionBits options); // 306
    virtual void dispatchExtendedGameControllerEvent(uint64_t ts, SInt32 dpadUp, SInt32 dpadDown, SInt32 dpadLeft, SInt32 dpadRight, SInt32 faceX, SInt32 faceY, SInt32 faceA, SInt32 faceB, SInt32 lShoulder, SInt32 rShoulder, SInt32 lTrigger, SInt32 rTrigger, SInt32 lThumbX, SInt32 lThumbY, SInt32 rThumbX, SInt32 rThumbY, IOOptionBits options); // 307
    virtual void dispatchBiometricEvent(uint64_t ts, SInt32 level, UInt32 eventType, IOOptionBits options);     // 308
    virtual IOHIDEvent *copyEventForClient(OSObject *copySpec, IOOptionBits options, void *clientContext);      // 309
    virtual OSObject *copyPropertyForClient(const char *key, void *clientContext) const;                        // 310
    virtual IOReturn setPropertiesForClient(OSObject *properties, void *clientContext);                         // 311
    virtual bool openForClient(IOService *client, IOOptionBits options, OSDictionary *property, void **clientContext); // 312
    virtual void closeForClient(IOService *client, void *clientContext, IOOptionBits options);                  // 313
    virtual void dispatchExtendedGameControllerEventWithThumbstickButtons(uint64_t ts, SInt32 dpadUp, SInt32 dpadDown, SInt32 dpadLeft, SInt32 dpadRight, SInt32 faceX, SInt32 faceY, SInt32 faceA, SInt32 faceB, SInt32 lShoulder, SInt32 rShoulder, SInt32 lTrigger, SInt32 rTrigger, SInt32 lThumbX, SInt32 lThumbY, SInt32 rThumbX, SInt32 rThumbY, SInt32 lThumbBtn, SInt32 rThumbBtn, IOOptionBits options); // 314
    virtual IOHIDEvent *copyMatchingEvent(OSDictionary *matching);                                              // 315
    virtual void dispatchScrollWheelEventWithFixed(uint64_t ts, SInt32 dy, SInt32 dx, SInt32 dz, IOOptionBits options); // 316
    virtual void dispatchKeyboardEvent(uint64_t ts, UInt32 usagePage, UInt32 usage, UInt32 value, UInt8 repeat, UInt8 flags, UInt8 keyCode, IOOptionBits options); // 317
    virtual void completeCopyEvent(OSAction *action, IOHIDEvent *event, uint64_t context);                      // 318
    virtual void completeSetProperties(OSAction *action, IOReturn status, uint64_t context);                    // 319
    virtual void completeSetLED(OSAction *action, IOReturn status, uint64_t context);                           // 320
    virtual void dispatchExtendedGameControllerEventWithOptionalButtons(uint64_t ts, SInt32 a0, SInt32 a1, SInt32 a2, SInt32 a3, SInt32 a4, SInt32 a5, SInt32 a6, SInt32 a7, SInt32 a8, SInt32 a9, SInt32 a10, SInt32 a11, SInt32 a12, SInt32 a13, SInt32 a14, SInt32 a15, SInt32 a16, SInt32 a17, SInt32 a18, SInt32 a19, SInt32 a20, SInt32 a21, IOOptionBits options); // 321
    virtual void dispatchExtendedGameControllerEventWithOptionalBottomButtons(uint64_t ts, SInt32 a0, SInt32 a1, SInt32 a2, SInt32 a3, SInt32 a4, SInt32 a5, SInt32 a6, SInt32 a7, SInt32 a8, SInt32 a9, SInt32 a10, SInt32 a11, SInt32 a12, SInt32 a13, SInt32 a14, SInt32 a15, SInt32 a16, SInt32 a17, SInt32 a18, SInt32 a19, SInt32 a20, SInt32 a21, SInt32 a22, SInt32 a23, IOOptionBits options); // 322
    virtual void _RESERVEDIOHIDEventService29();                                                                // 323
    virtual void _RESERVEDIOHIDEventService30();                                                                // 324
    virtual void _RESERVEDIOHIDEventService31();                                                                // 325
};

static_assert(sizeof(IOHIDEventService) == 0xc8, "IOHIDEventService size must match 26C5035r IOHIDFamily");
