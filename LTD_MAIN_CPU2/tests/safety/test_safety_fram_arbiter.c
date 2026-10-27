/* 主机验证：编译实际仲裁器与BSP，HAL、IRQ及FRAM芯片为模型。 */
#include "mb85rs2m_internal.h"
#ifndef BASELINE_BUILD
#include "../../Services/Safety/Internal/Arbiter/safety_fram_internal.h"
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

SPI_HandleTypeDef hspi4;
static uint32_t irq_mask, exception_number, cs, transfers, failure_at, failure_kind, stage, chip_address;
static uint32_t inject_reentry, inject_corrupt, reentry_result, trace;
static uint8_t memory[FRAM_CAPACITY_BYTES];
static uint8_t command;
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FRAM_ASSERT:%d:%s\n",__LINE__,#x); exit(91); } } while (0)

/* 只模拟当前异常号和中断屏蔽，不证明ARM内存序或真实IRQ时序。 */
uint32_t __get_PRIMASK(void) { return irq_mask; }
uint32_t __get_IPSR(void) { return exception_number; }
void __disable_irq(void) { irq_mask=1U; }
void __enable_irq(void) { irq_mask=0U; }
void __set_PRIMASK(uint32_t mask) { irq_mask=mask; }
void __DMB(void) { }

/* 对可见SPI事件和有效载荷形成确定性对照摘要。 */
static void Hash(uint32_t value) { trace=(trace^value)*16777619U; }
void HAL_GPIO_WritePin(void *port,uint32_t pin,uint32_t level)
{
    (void)port;(void)pin;Hash(0x100U+level);cs=level;if(level==GPIO_PIN_RESET){stage=0U;}
}

/* 每个HAL传输阶段可注入具体底层错误；重入只触发一次。 */
static HAL_StatusTypeDef NextStatus(void)
{
    transfers++;
    if(inject_reentry){uint8_t b=3U;inject_reentry=0U;reentry_result=FRAM_Write(&b,0x1000U,1U);}
#ifndef BASELINE_BUILD
    if(inject_corrupt){inject_corrupt=0U;SafetyFram_TestCorrupt();}
#endif
    return transfers==failure_at?(HAL_StatusTypeDef)failure_kind:HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi,uint8_t *data,uint16_t length,uint32_t timeout)
{
    (void)spi;CHECK(cs==GPIO_PIN_RESET&&timeout==5U);Hash(0x200U+length);
    for(uint32_t i=0U;i<length;i++)Hash(data[i]);
    HAL_StatusTypeDef result=NextStatus();Hash(result);if(result!=HAL_OK)return result;
    if(stage==0U){CHECK(length==1U);command=data[0];stage=1U;}
    else if(stage==1U){CHECK(length==3U);chip_address=((uint32_t)data[0]<<16U)|((uint32_t)data[1]<<8U)|data[2];stage=2U;}
    else {CHECK(command==MB_WRITEDATA&&chip_address+length<=FRAM_CAPACITY_BYTES);memcpy(memory+chip_address,data,length);}
    return result;
}
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *spi,uint8_t *data,uint16_t length,uint32_t timeout)
{
    (void)spi;CHECK(cs==GPIO_PIN_RESET&&timeout==5U&&command==MB_READDATA&&stage==2U);Hash(0x300U+length);
    HAL_StatusTypeDef result=NextStatus();Hash(result);if(result==HAL_OK)memcpy(data,memory+chip_address,length);return result;
}

/* 每组都清理原驱动状态；不通过任何产品复位接口重开S1故障门。 */
static void Reset(void)
{
    irq_mask=0U;exception_number=0U;cs=GPIO_PIN_SET;transfers=0U;failure_at=0U;failure_kind=0U;stage=0U;chip_address=0U;
    inject_reentry=0U;inject_corrupt=0U;reentry_result=99U;trace=2166136261U;command=0U;
    FRAM_ExitEmergencyOwner();FRAM_ReleaseEmergencyReservation();FRAM_SetNormalWriteInhibitedFromISR(false);
#ifndef BASELINE_BUILD
    SafetyFram_TestReset();
#endif
}

/* 逐项比较实际旧BSP与新兼容路径的状态、数据、SPI事件、CS和原IRQ状态。 */
static void Common(void)
{
    static const uint32_t ordinary[]={0U,0x7fcU,0x800U,0x1000U,0x1040U,0x1080U,0x10c0U,0x1100U,0x1140U,0x1180U,0x1194U};
    static const uint32_t emergency[]={0x1000U,0x1040U,0x1180U,0x1194U};
    uint32_t digest=2166136261U,count=0U;
    for(uint32_t owner=0U;owner<2U;owner++)
    for(uint32_t a=0U;a<(owner?4U:11U);a++)
    for(uint32_t mask=0U;mask<2U;mask++)
    for(uint32_t context=0U;context<2U;context++)
    for(uint32_t power=0U;power<2U;power++)
    for(uint32_t reserve=0U;reserve<2U;reserve++)
    for(uint32_t writing=0U;writing<2U;writing++)
    for(uint32_t failure=0U;failure<5U;failure++)
    for(uint32_t kind=0U;kind<4U;kind++){
        Reset();uint32_t address=owner?emergency[a]:ordinary[a];uint8_t data[4]={5U,6U,7U,8U};memset(memory+address,0xa5,4U);
        if(owner)FRAM_EnterEmergencyOwner();if(reserve)FRAM_RequestEmergencyReservationFromISR();FRAM_SetNormalWriteInhibitedFromISR(power!=0U);
        irq_mask=mask;exception_number=context?14U:0U;failure_at=failure;failure_kind=kind;
        FRAM_Status result=writing?FRAM_Write(data,address,4U):FRAM_Read(data,address,4U);
        CHECK(irq_mask==mask);CHECK(cs==GPIO_PIN_SET);Hash(result);Hash(transfers);Hash(cs);
        for(uint32_t i=0U;i<4U;i++){Hash(data[i]);Hash(memory[address+i]);}digest=(digest^trace)*16777619U;count++;
    }
    Reset();uint8_t b=9U;inject_reentry=1U;CHECK(FRAM_Write(&b,0x1000U,1U)==FRAM_STATUS_OK);CHECK(reentry_result==FRAM_STATUS_BUSY);
    digest=(digest^trace)*16777619U;count++;
    printf("FRAM_COMMON=%u:%08x\n",count,digest);
}

#ifndef BASELINE_BUILD
/* 原票、子范围、模式、上下文、并发及关闭后的保留写者均受真实账本核验。 */
static void Ownership(void)
{
    uint8_t b=9U;
    Reset();CHECK(FRAM_RawWrite(&b,0U,1U,1U)!=FRAM_STATUS_OK&&transfers==0U);
    CHECK(FRAM_Write(&b,0x1200U,1U)==FRAM_STATUS_OUT_OF_RANGE&&transfers==0U);
    CHECK(FRAM_Read(&b,0x2000U,1U)==FRAM_STATUS_OUT_OF_RANGE&&transfers==0U);
    CHECK(FRAM_Write(NULL,0U,1U)==FRAM_STATUS_INVALID_ARGUMENT);
    CHECK(FRAM_Write(&b,UINT32_MAX,1U)==FRAM_STATUS_OUT_OF_RANGE);
    CHECK(FRAM_Write(&b,0U,65536U)==FRAM_STATUS_INVALID_ARGUMENT);
    SafetyFramTransaction t=SafetyFram_Begin(SAFETY_FRAM_OWNER_ORDINARY,0U,8U,SAFETY_FRAM_WRITE);
    CHECK(t.status==SAFETY_FRAM_OK);CHECK(FRAM_Write(&b,0U,1U)==FRAM_STATUS_BUSY);
    CHECK(FRAM_RawWrite(&b,0U,1U,t.ticket+1U)!=FRAM_STATUS_OK&&transfers==0U);
    SafetyFramTransaction wrong=t;wrong.ticket++;CHECK(SafetyFram_WriteChunk(wrong,0U,&b,1U)!=SAFETY_FRAM_OK&&transfers==0U);
    CHECK(SafetyFram_WriteChunk(t,7U,&b,2U)!=SAFETY_FRAM_OK&&transfers==0U);
    CHECK(SafetyFram_WriteChunk(t,UINT32_MAX,&b,1U)!=SAFETY_FRAM_OK&&transfers==0U);
    exception_number=14U;CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)!=SAFETY_FRAM_OK&&transfers==0U);exception_number=0U;
    irq_mask=1U;CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)!=SAFETY_FRAM_OK&&transfers==0U);irq_mask=0U;
    CHECK(SafetyFram_CloseOrdinaryWrites()==SAFETY_FRAM_BUSY);CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)==SAFETY_FRAM_OK);
    CHECK(SafetyFram_End(t)==SAFETY_FRAM_OK);CHECK(SafetyFram_CloseOrdinaryWrites()==SAFETY_FRAM_OK);
    CHECK(FRAM_Write(&b,0U,1U)==FRAM_STATUS_BUSY);CHECK(FRAM_Read(&b,0U,1U)==FRAM_STATUS_OK);
    t=SafetyFram_Begin(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,SAFETY_FRAM_RESTORE_JOURNAL_A,8U,SAFETY_FRAM_WRITE);
    CHECK(t.status==SAFETY_FRAM_OK);FRAM_SetNormalWriteInhibitedFromISR(true);CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)==SAFETY_FRAM_BUSY);
    FRAM_SetNormalWriteInhibitedFromISR(false);FRAM_RequestEmergencyReservationFromISR();CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)==SAFETY_FRAM_BUSY);
    FRAM_ReleaseEmergencyReservation();CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)==SAFETY_FRAM_OK);CHECK(SafetyFram_End(t)==SAFETY_FRAM_OK);
    FRAM_EnterEmergencyOwner();FRAM_SetNormalWriteInhibitedFromISR(true);FRAM_RequestEmergencyReservationFromISR();
    CHECK(FRAM_Write(&b,0x1000U,1U)==FRAM_STATUS_OK);CHECK(FRAM_Write(&b,0x2000U,1U)==FRAM_STATUS_OUT_OF_RANGE);
    Reset();t=SafetyFram_Begin(SAFETY_FRAM_OWNER_SENSOR_IDENTITY,0x1100U,64U,SAFETY_FRAM_READ);
    CHECK(t.status==SAFETY_FRAM_OK);CHECK(SafetyFram_WriteChunk(t,0U,&b,1U)!=SAFETY_FRAM_OK&&transfers==0U);CHECK(SafetyFram_Read(t,0U,&b,1U)==SAFETY_FRAM_OK);
    CHECK(SafetyFram_End(t)==SAFETY_FRAM_OK);SafetyFramTransaction current=SafetyFram_Begin(SAFETY_FRAM_OWNER_SENSOR_IDENTITY,0x1100U,64U,SAFETY_FRAM_WRITE);
    CHECK(SafetyFram_End(t)==SAFETY_FRAM_INVALID_ARGUMENT);CHECK(SafetyFram_WriteChunk(current,0U,&b,1U)==SAFETY_FRAM_STATE_ERROR);CHECK(SafetyFram_End(current)==SAFETY_FRAM_STATE_ERROR);
    Reset();SafetyFram_TestCorrupt();CHECK(FRAM_Write(&b,0U,1U)==FRAM_STATUS_HAL_ERROR&&transfers==0U);
    Reset();SafetyFram_TestExhaust();CHECK(FRAM_Write(&b,0U,1U)==FRAM_STATUS_HAL_ERROR&&transfers==0U);
    Reset();irq_mask=1U;CHECK(SafetyFram_Begin(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,0x2000U,8U,SAFETY_FRAM_WRITE).status==SAFETY_FRAM_BUSY&&irq_mask==1U);
    Reset();t=SafetyFram_Begin(SAFETY_FRAM_OWNER_ORDINARY,0U,8U,SAFETY_FRAM_WRITE);exception_number=14U;
    CHECK(SafetyFram_End(t)==SAFETY_FRAM_INVALID_ARGUMENT);exception_number=0U;CHECK(SafetyFram_End(t)==SAFETY_FRAM_STATE_ERROR);
    Reset();inject_corrupt=1U;CHECK(FRAM_Write(&b,0U,1U)==FRAM_STATUS_HAL_ERROR);
    static const uint32_t ranges[][3]={{SAFETY_FRAM_OWNER_BOOT_INCARNATION,0x1200U,64U},{SAFETY_FRAM_OWNER_BOOT_INCARNATION,0x1240U,64U},
        {SAFETY_FRAM_OWNER_BOOT_MARKER,0x1300U,128U},{SAFETY_FRAM_OWNER_BOOT_MARKER,0x1380U,128U},
        {SAFETY_FRAM_OWNER_RESTORE_JOURNAL,0x2000U,4096U},{SAFETY_FRAM_OWNER_RESTORE_JOURNAL,0x3000U,4096U},
        {SAFETY_FRAM_OWNER_SENSOR_IDENTITY,0x1100U,64U},{SAFETY_FRAM_OWNER_SENSOR_IDENTITY,0x1140U,64U}};
    for(uint32_t i=0U;i<8U;i++){
        Reset();t=SafetyFram_Begin((SafetyFramOwner)ranges[i][0],ranges[i][1],ranges[i][2],SAFETY_FRAM_WRITE);
        CHECK(t.status==SAFETY_FRAM_OK&&SafetyFram_End(t)==SAFETY_FRAM_OK);
        CHECK(SafetyFram_Begin((SafetyFramOwner)ranges[i][0],ranges[i][1]+ranges[i][2]-1U,2U,SAFETY_FRAM_WRITE).status==SAFETY_FRAM_OUT_OF_RANGE);
        CHECK(SafetyFram_Begin((SafetyFramOwner)ranges[i][0],UINT32_MAX,2U,SAFETY_FRAM_WRITE).status==SAFETY_FRAM_OUT_OF_RANGE);
        CHECK(SafetyFram_Begin((SafetyFramOwner)ranges[i][0],ranges[i][1],0U,SAFETY_FRAM_WRITE).status==SAFETY_FRAM_OUT_OF_RANGE);
    }
    puts("FRAM_OWNERSHIP=PASS;actual BSP+S1;HAL/IRQ/chip modeled");
}
#endif

int main(void)
{
    Common();
#ifndef BASELINE_BUILD
    Ownership();
#endif
    return 0;
}
