
# SIPAG – Smart Integrated Predictive AVF Guard

### A Multimodal Non-Invasive Screening System for Early Detection of Arteriovenous Fistula Dysfunction

---

##  Project Overview

**SIPAG (Smart Integrated Predictive AVF Guard)** is a biomedical engineering project focused on developing a non-invasive multimodal screening system to support the assessment of arteriovenous fistula (AVF) function in patients undergoing haemodialysis.

The system combines **bilateral photoplethysmography (PPG)** and **dual piezoelectric contact sensing** to capture complementary physiological and mechanical information associated with vascular access function.

The objective is to investigate whether combining peripheral perfusion characteristics and AVF-related vibration signals can provide useful indicators for screening potential vascular access dysfunction.

> **Note:** SIPAG is intended as a screening and monitoring support system, not a standalone diagnostic device.

---

##  Problem Statement

Arteriovenous fistulas are widely used as vascular access for haemodialysis. Changes in vascular access function may affect dialysis adequacy and require clinical evaluation.

Conventional surveillance methods can involve clinical examination and additional investigations. SIPAG explores a non-invasive sensing approach to capture complementary physiological and mechanical parameters that may support early screening.

---

##  Proposed System

The final prototype uses two sensing modalities:

### 1. Bilateral PPG Sensing

Two PPG sensing units are used simultaneously on the thumbs of the AVF-side and contralateral hands.

The contralateral hand serves as a physiological reference for comparison.

**Parameters of Interest:**
- Perfusion Index (PI)
- Pulse amplitude
- AC/DC ratio
- Pulse rise time
- Pulse width
- Pulse timing characteristics
- Signal quality indicators

### 2. Dual Piezoelectric Contact Sensing

Two piezoelectric contact sensors are arranged in a measurement-reference configuration.

- **Primary Sensor:** Positioned over the AVF to capture vibration signals associated with vascular thrill.
- **Reference Sensor:** Positioned at a nearby non-AVF location to capture background noise and unwanted vibrations.

The reference signal is intended to support noise cancellation and improve the extraction of AVF-related vibration characteristics.

**Parameters of Interest:**
- RMS amplitude
- Signal energy
- Peak amplitude
- Dominant frequency
- Spectral centroid
- Spectral entropy

### 3. ESP32-Based Data Acquisition

The ESP32 serves as the central microcontroller for sensor acquisition and system integration.

The acquisition system is designed to support synchronized collection of PPG and piezoelectric signals for subsequent processing and analysis.

---

##  System Architecture

```text
       BILATERAL PPG SENSING
                 |
                 |
       DUAL PIEZOELECTRIC
         CONTACT SENSING
                 |
                 ▼
        ESP32 DATA ACQUISITION
                 |
                 ▼
        SIGNAL PREPROCESSING
                 |
                 ▼
         FEATURE EXTRACTION
                 |
                 ▼
      MULTIMODAL FEATURE
           INTEGRATION
                 |
                 ▼
        SCREENING ASSESSMENT
```

The two sensing modalities provide complementary information:

- **Bilateral PPG:** Provides comparative peripheral perfusion characteristics.
- **Dual Piezoelectric Sensing:** Provides AVF-related mechanical vibration characteristics with a reference-based noise cancellation approach.

---

##  Hardware Components

- ESP32 microcontroller
- Two PPG sensing units
- Two piezoelectric contact sensors
- Supporting electronic components
- Signal-conditioning circuitry

---

##  Software and Processing

- **Embedded Development:** C/C++
- **Signal Processing and Analysis:** Python / MATLAB, as applicable to the implemented pipeline
- **Microcontroller Platform:** ESP32

---

##  Current Development Status

**Prototype Development and Testing**

Current work focuses on:

- Sensor integration
- Signal acquisition
- Signal quality assessment
- Signal preprocessing
- Evaluation of the multimodal sensing approach

---

##  Expected Outcome

The intended outcome is a non-invasive prototype that combines bilateral peripheral perfusion assessment with AVF-related vibration monitoring to investigate potential indicators of vascular access dysfunction.

---

##  Limitations

- The prototype is under development and testing.
- Screening performance requires systematic validation.
- Clinical diagnostic capability has not been established.
- Further evaluation with appropriate clinical protocols and ethical approvals is required.

---

##  Future Scope

- Improvement of bilateral PPG signal quality.
- Optimization of reference-based piezoelectric noise cancellation.
- Development of robust multimodal feature integration.
- Evaluation using clinically relevant datasets and measurements.
- Further clinical validation.

---

##  Project Focus

`Biomedical Instrumentation` `Photoplethysmography` `Piezoelectric Sensing` `Signal Processing` `Embedded Systems` `Haemodialysis` `Vascular Access Monitoring`

---

**Disclaimer:** This project is an academic engineering prototype and is not intended to replace clinical assessment or medical diagnosis.
