#define CHAN_PWM_TRAI 2
#define CHAN_PWM_PHAI 3

#define MOTOR_TRAI_TIEN 4
#define MOTOR_TRAI_LUI 5
#define MOTOR_PHAI_TIEN 6
#define MOTOR_PHAI_LUI 7


// ===== SENSOR =====
const uint8_t CHAN_CAM_BIEN[] = {A0,A4,A1,A5,A2,A6,A3,A7};

const int TRONG_SO[8] = {-7,-5,-3,-1,1,3,5,7};


// ===== CALIBRATION =====
int minSensor[8];
int maxSensor[8];
int nguong[8];


// ===== THÔNG SỐ =====
int tocDoCoBan = 150;
int tocDoToiDa = 255;


// ===== PID =====
float Kp = 30;
float Ki = 0.01;
float Kd = 70;

float P = 0;
float I = 0;
float D = 0;

float saiSo = 0;
float saiSoTruoc = 0;

int giaTriPID = 0;


// ===== TRẠNG THÁI =====
bool dangChay = false;
bool daDung = false;

int demDung = 0;



// ================= SETUP =================
void setup()
{
  pinMode(CHAN_PWM_TRAI, OUTPUT);
  pinMode(CHAN_PWM_PHAI, OUTPUT);

  pinMode(MOTOR_TRAI_TIEN, OUTPUT);
  pinMode(MOTOR_TRAI_LUI, OUTPUT);
  pinMode(MOTOR_PHAI_TIEN, OUTPUT);
  pinMode(MOTOR_PHAI_LUI, OUTPUT);

  Serial.begin(115200);

  delay(1000);

  calibrate_sensor();

  cho_dat_len_line();
}



// ================= LOOP =================
void loop()
{
  if(dangChay)
  {
    doc_cam_bien();
    tinh_PID();
    dieu_khien_dong_co();

    delay(5);
  }
  else
  {
    phanh_xe();
  }
}



// ================= CALIBRATION =================
void calibrate_sensor()
{
  Serial.println("Dang calibration...");

  for(int i=0;i<8;i++)
  {
    minSensor[i] = 1023;
    maxSensor[i] = 0;
  }

  for(int t=0;t<250;t++)
  {
    for(int i=0;i<8;i++)
    {
      int val = analogRead(CHAN_CAM_BIEN[i]);

      if(val < minSensor[i]) minSensor[i] = val;
      if(val > maxSensor[i]) maxSensor[i] = val;
    }

    delay(5);
  }

  for(int i=0;i<8;i++)
  {
    nguong[i] = (minSensor[i] + maxSensor[i]) / 2;
  }

  Serial.println("Calibration xong");
}



// ================= CHỜ ĐẶT XE LÊN LINE =================
void cho_dat_len_line()
{
  Serial.println("Dat xe len line...");

  while(true)
  {
    int dem = 0;

    for(int i=0;i<8;i++)
    {
      int val = analogRead(CHAN_CAM_BIEN[i]);

      if(val < nguong[i])
        dem++;
    }

    if(dem >= 3)
    {
      dangChay = true;
      Serial.println("Bat dau chay");
      delay(500);
      break;
    }
  }
}



// ================= ĐỌC SENSOR =================
void doc_cam_bien()
{
  int tuSo = 0;
  int mauSo = 0;

  for(int i=0;i<8;i++)
  {
    int val = analogRead(CHAN_CAM_BIEN[i]);

    if(val < nguong[i])
      val = 1;
    else
      val = 0;

    tuSo += val * TRONG_SO[i];
    mauSo += val;
  }


  if(mauSo != 0)
  {
    saiSo = (float)tuSo / mauSo;
  }
  else
  {
    if(saiSoTruoc < 0)
      saiSo = -8;
    else
      saiSo = 8;
  }


  // ===== phát hiện vạch ngang =====
  if(mauSo >= 8)
  {
    demDung++;

    if(demDung > 5)
      dangChay = false;
  }
  else
  {
    demDung = 0;
  }
}



// ================= PID =================
void tinh_PID()
{
  P = saiSo;

  if(abs(saiSo) < 7)
  {
    I += Ki * saiSo;
    I = constrain(I,-40,40);
  }
  else
  {
    I = 0;
  }

  D = (saiSo - saiSoTruoc);

  giaTriPID = (Kp * P) + I + (Kd * D);

  giaTriPID = constrain(giaTriPID,-255,255);

  saiSoTruoc = saiSo;
}



// ================= MOTOR =================
void set_dong_co(int trai, int phai)
{
  if(trai >= 0)
  {
    digitalWrite(MOTOR_TRAI_TIEN,HIGH);
    digitalWrite(MOTOR_TRAI_LUI,LOW);
  }
  else
  {
    digitalWrite(MOTOR_TRAI_TIEN,LOW);
    digitalWrite(MOTOR_TRAI_LUI,HIGH);
    trai = -trai;
  }

  if(phai >= 0)
  {
    digitalWrite(MOTOR_PHAI_TIEN,HIGH);
    digitalWrite(MOTOR_PHAI_LUI,LOW);
  }
  else
  {
    digitalWrite(MOTOR_PHAI_TIEN,LOW);
    digitalWrite(MOTOR_PHAI_LUI,HIGH);
    phai = -phai;
  }

  analogWrite(CHAN_PWM_TRAI, constrain(trai,0,tocDoToiDa));
  analogWrite(CHAN_PWM_PHAI, constrain(phai,0,tocDoToiDa));
}



// ================= ĐIỀU KHIỂN XE =================
void dieu_khien_dong_co()
{
  int tocDoDong = tocDoCoBan - abs(saiSo)*abs(saiSo)*3;

  tocDoDong = constrain(tocDoDong,100,tocDoCoBan);

  int trai  = tocDoDong + giaTriPID;
  int phai = tocDoDong - giaTriPID;

  set_dong_co(trai,phai);
}



// ================= PHANH =================
void phanh_xe()
{
  if(!daDung)
  {
    digitalWrite(MOTOR_TRAI_LUI,HIGH);
    digitalWrite(MOTOR_PHAI_LUI,HIGH);

    analogWrite(CHAN_PWM_TRAI,200);
    analogWrite(CHAN_PWM_PHAI,200);

    delay(60);

    daDung = true;
  }

  analogWrite(CHAN_PWM_TRAI,0);
  analogWrite(CHAN_PWM_PHAI,0);
}