/**
************************************************************
* @file         ringbuffer.c
* @brief        Loop buffer processing
* @author       Gizwits
* @date         2017-07-19
* @version      V03030000
* @copyright    Gizwits
*
* @note         Gizwits is only for smart hardware
*               Gizwits Smart Cloud for Smart Products
*               Links | Value Added | Open | Neutral | Safety | Own | Free | Ecology
*               www.gizwits.com
*
***********************************************************/
#include "ringBuffer.h"
#include "common.h"

int8_t ICACHE_FLASH_ATTR rbCreate(rb_t* rb)
{
    if(NULL == rb)
    {
        return -1;
    }

    rb->rbHead = rb->rbBuff;
    rb->rbTail = rb->rbBuff;
    return 0;
}

int8_t ICACHE_FLASH_ATTR rbDelete(rb_t* rb)
{
    if(NULL == rb)
    {
        return -1;
    }

    rb->rbBuff = NULL;
    rb->rbHead = NULL;
    rb->rbTail = NULL;
    rb->rbCapacity = 0;
		return 0;
}

int32_t ICACHE_FLASH_ATTR rbCapacity(rb_t *rb)
{
    if(NULL == rb)
    {
        return -1;
    }

    return rb->rbCapacity;
}

int32_t ICACHE_FLASH_ATTR rbCanRead(rb_t *rb)
{
    if(NULL == rb)
    {
        return -1;
    }

    if (rb->rbHead == rb->rbTail)
    {
        return 0;
    }

    if (rb->rbHead < rb->rbTail)
    {
        return rb->rbTail - rb->rbHead;
    }

    return rbCapacity(rb) - (rb->rbHead - rb->rbTail);
}

int32_t ICACHE_FLASH_ATTR rbCanWrite(rb_t *rb)
{
    if(NULL == rb)
    {
        return -1;
    }

    return rbCapacity(rb) - rbCanRead(rb);
}

int32_t ICACHE_FLASH_ATTR rbRead(rb_t *rb, void *data, size_t count)
{
    size_t available;
    size_t first;

    if(rb == NULL || data == NULL)
    {
        return -1;
    }

    available = (size_t)rbCanRead(rb);
    if(count > available)
    {
        count = available;
    }
    first = (size_t)(rb->rbBuff + rb->rbCapacity - rb->rbHead);
    if(count < first)
    {
        memcpy(data, rb->rbHead, count);
        rb->rbHead += count;
    }
    else
    {
        memcpy(data, rb->rbHead, first);
        memcpy((uint8_t *)data + first, rb->rbBuff, count - first);
        rb->rbHead = rb->rbBuff + (count - first);
    }
    return (int32_t)count;
}

int32_t ICACHE_FLASH_ATTR rbWrite(rb_t *rb, const void *data, size_t count)
{
    size_t first;

    if(rb == NULL || data == NULL)
    {
        return -1;
    }
    if(count >= (size_t)rbCanWrite(rb))
    {
        return -2;
    }

    first = (size_t)(rb->rbBuff + rb->rbCapacity - rb->rbTail);
    if(count < first)
    {
        memcpy(rb->rbTail, data, count);
        rb->rbTail += count;
    }
    else
    {
        memcpy(rb->rbTail, data, first);
        memcpy(rb->rbBuff, (const uint8_t *)data + first, count - first);
        rb->rbTail = rb->rbBuff + (count - first);
    }
    return (int32_t)count;
}
