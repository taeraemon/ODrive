
#include "stm32_spi_arbiter.hpp"
#include "stm32_system.h"
#include "utils.hpp"
#include <cmsis_os.h>

bool equals(const SPI_InitTypeDef& lhs, const SPI_InitTypeDef& rhs) {
  return (lhs.Mode == rhs.Mode)
      && (lhs.Direction == rhs.Direction)
      && (lhs.DataSize == rhs.DataSize)
      && (lhs.CLKPolarity == rhs.CLKPolarity)
      && (lhs.CLKPhase == rhs.CLKPhase)
      && (lhs.NSS == rhs.NSS)
      && (lhs.BaudRatePrescaler == rhs.BaudRatePrescaler)
      && (lhs.FirstBit == rhs.FirstBit)
      && (lhs.TIMode == rhs.TIMode)
      && (lhs.CRCCalculation == rhs.CRCCalculation)
      && (lhs.CRCPolynomial == rhs.CRCPolynomial);
}

bool Stm32SpiArbiter::acquire_task(SpiTask* task) {
    return !__atomic_exchange_n(&task->is_in_use, true, __ATOMIC_SEQ_CST);
}

void Stm32SpiArbiter::release_task(SpiTask* task) {
    task->is_in_use = false;
}

bool Stm32SpiArbiter::start() {
    if (!task_list_) {
        return false;
    }

    SpiTask& task = *task_list_;
    if (!equals(task.config, hspi_->Init)) {
        HAL_SPI_DeInit(hspi_);
        hspi_->Init = task.config;
        HAL_SPI_Init(hspi_);
        __HAL_SPI_ENABLE(hspi_);
    }
    task.ncs_gpio.write(false);
    
    HAL_StatusTypeDef status = HAL_ERROR;

    if (hspi_->hdmatx->State != HAL_DMA_STATE_READY || hspi_->hdmarx->State != HAL_DMA_STATE_READY) {
        // This can happen if the DMA or interrupt priorities are not configured properly.
        status = HAL_BUSY;
    } else if (task.tx_buf && task.rx_buf) {
        status = HAL_SPI_TransmitReceive_DMA(hspi_, (uint8_t*)task.tx_buf, task.rx_buf, task.length);
    } else if (task.tx_buf) {
        status = HAL_SPI_Transmit_DMA(hspi_, (uint8_t*)task.tx_buf, task.length);
    } else if (task.rx_buf) {
        status = HAL_SPI_Receive_DMA(hspi_, task.rx_buf, task.length);
    }

    if (status != HAL_OK) {
        task.ncs_gpio.write(true);
    }

    return status == HAL_OK;
}

void Stm32SpiArbiter::transfer_async(SpiTask* task) {
    bool was_empty = false;
    bool already_queued = false;

    // Append new task to task list.
    CRITICAL_SECTION() {
        SpiTask* volatile* ptr = &task_list_;
        while (*ptr) {
            if (*ptr == task) {
                // [Argos] Never link a task twice: that creates a cycle
                // (task->next == task) and the list walk above never ends
                // with interrupts disabled.
                already_queued = true;
                break;
            }
            ptr = &(*ptr)->next;
        }
        if (!already_queued) {
            // (0.5.6 cleared task->next before this walk, which also cut
            // the list short if the task was already in it.)
            task->next = nullptr;
            *ptr = task;
            was_empty = (ptr == &task_list_);
        }
    }

    if (already_queued) {
        // It is still pending and will complete (and call back) normally.
        stats_.double_enqueue++;
        return;
    }

    // [Argos] Always kick: start_queue() is a no-op while a transfer is in
    // flight. on_error() deliberately does not restart the queue (see there),
    // so the next enqueue (the sampling ISR, every control period) does it.
    (void)was_empty;
    start_queue();
}

// [Argos] Starts the head task unless a transfer is already in flight.
// A head that cannot be started is popped and failed (0.5.6 left it at the
// head forever, which stalled SPI3 until reboot), then the next one is tried.
void Stm32SpiArbiter::start_queue() {
    for (;;) {
        bool claimed = false;
        CRITICAL_SECTION() {
            if (task_list_ && !active_) {
                active_ = true;
                starting_ = true; // same critical section as the claim
                claimed = true;
            }
        }
        if (!claimed) {
            return;
        }
        bool ok = start();
        starting_ = false;
        if (ok) {
            return;
        }
        stats_.start_fail++;
        finish_head(false);
    }
}

// [Argos] Pops the head task (raising its CS) and reports the result.
// The task is unlinked BEFORE its callback runs: in 0.5.6 the callback
// released the task first, so the sampling ISR (higher priority) could
// re-enqueue it while it was still the head, producing task->next == task.
void Stm32SpiArbiter::finish_head(bool success, SpiTask* expected) {
    SpiTask* task = nullptr;
    CRITICAL_SECTION() {
        task = task_list_;
        if (task && (!expected || task == expected)) {
            // Raise CS before the bus is released: otherwise a preempting
            // start() could pull another CS low while this one is still low.
            task->ncs_gpio.write(true);
            task_list_ = task->next;
            active_ = false;
        } else {
            task = nullptr;
        }
    }
    if (!task) {
        return;
    }
    if (task->on_complete) {
        (*task->on_complete)(task->on_complete_ctx, success);
    }
}

// [Argos] Stops both DMA streams and flushes SPI so the next start() works.
// After a DMA error HAL only disables the faulting stream; the other one
// stays enabled/BUSY and every later start() would fail with HAL_BUSY.
// Bounded busy-waits only: this can run in an ISR where HAL_GetTick() does
// not advance.
void Stm32SpiArbiter::reset_bus() {
    CLEAR_BIT(hspi_->Instance->CR2, SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
    DMA_HandleTypeDef* dmas[] = {hspi_->hdmatx, hspi_->hdmarx};
    for (DMA_HandleTypeDef* hdma : dmas) {
        hdma->Instance->CR &= ~(DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_HT);
        hdma->Instance->FCR &= ~(DMA_IT_FE);
        __HAL_DMA_DISABLE(hdma);
        for (uint32_t i = 0; (i < 1000) && (hdma->Instance->CR & DMA_SxCR_EN); ++i) {}
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma) | __HAL_DMA_GET_HT_FLAG_INDEX(hdma)
                                 | __HAL_DMA_GET_TE_FLAG_INDEX(hdma) | __HAL_DMA_GET_DME_FLAG_INDEX(hdma)
                                 | __HAL_DMA_GET_FE_FLAG_INDEX(hdma));
        hdma->ErrorCode = HAL_DMA_ERROR_NONE;
        hdma->State = HAL_DMA_STATE_READY;
        __HAL_UNLOCK(hdma);
    }
    // Let a frame already on the wire finish, then drop its RX word.
    for (uint32_t i = 0; (i < 5000) && (hspi_->Instance->SR & SPI_FLAG_BSY); ++i) {} // > one 16-bit frame even at prescaler 32
    __HAL_SPI_CLEAR_OVRFLAG(hspi_);
    hspi_->ErrorCode = HAL_SPI_ERROR_NONE;
    hspi_->State = HAL_SPI_STATE_READY;
    __HAL_UNLOCK(hspi_);
    stats_.bus_reset++;
}

// Removes a task that has not completed (thread context only).
// Returns false if it must be retried later (completed meanwhile, or another
// thread is in the middle of starting it).
bool Stm32SpiArbiter::abort_task(SpiTask* task) {
    // Mask NVIC priorities 3..15 (SPI3 DMA TX/RX completion, and PendSV so no
    // other thread runs) while deciding and aborting. Otherwise the transfer
    // could complete and the NEXT task start, and the abort would kill that
    // one instead. The sampling ISR (priority 0) may still enqueue, which is
    // fine: the list is never empty while our task is the head.
    uint32_t old_basepri = __get_BASEPRI();
    __set_BASEPRI(3 << (8 - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();

    bool found = false;
    bool retry = false;
    CRITICAL_SECTION() {
        if (task_list_ == task) {
            if (starting_) {
                retry = true;
            } else {
                found = true;
            }
        } else {
            for (SpiTask* volatile* ptr = &task_list_; *ptr; ptr = &(*ptr)->next) {
                if (*ptr == task) {
                    *ptr = task->next; // not started yet: just unlink
                    found = true;
                    task = nullptr;
                    break;
                }
            }
        }
    }

    if (found && task) {
        // It is the head. If it never got started (active_ false) there is
        // nothing on the bus; otherwise stop the DMA.
        if (active_) {
            reset_bus();
        }
        finish_head(false, task);
    }

    __set_BASEPRI(old_basepri);
    __DSB();
    __ISB();

    if (found) {
        start_queue();
    }
    return found && !retry;
}

// TODO: this currently only works when called in a CMSIS thread.
bool Stm32SpiArbiter::transfer(SPI_InitTypeDef config, Stm32Gpio ncs_gpio, const uint8_t* tx_buf, uint8_t* rx_buf, size_t length, uint32_t timeout_ms) {
    volatile uint8_t result = 0xff;

    SpiTask task = {
        .config = config,
        .ncs_gpio = ncs_gpio,
        .tx_buf = tx_buf,
        .rx_buf = rx_buf,
        .length = length,
        .on_complete = [](void* ctx, bool success) { *(volatile uint8_t*)ctx = success ? 1 : 0; },
        .on_complete_ctx = (void*)&result,
        .is_in_use = false,
        .next = nullptr
    };

    transfer_async(&task);

    // [Argos] 0.5.6 ignored timeout_ms and could block the calling thread
    // forever. The task lives on this stack, so it must be unlinked before
    // returning on timeout.
    uint32_t t0 = HAL_GetTick();
    while (result == 0xff) {
        if ((HAL_GetTick() - t0) > timeout_ms) {
            if (abort_task(&task)) {
                stats_.timeout++;
                return false;
            }
        }
        start_queue(); // [Argos] kick, in case no one else enqueues
        osDelay(1);
    }

    return result == 1;
}

void Stm32SpiArbiter::on_complete() {
    if (!task_list_ || !active_) {
        return; // this should not happen
    }
    finish_head(true);
    start_queue();
}

void Stm32SpiArbiter::on_error() {
    stats_.error_cb++;
    stats_.last_hal_error = hspi_->ErrorCode;
    reset_bus();
    if (!task_list_ || !active_) {
        return;
    }
    finish_head(false);
    // [Argos] Do NOT start the next task here. A TX-stream error (prio 3) can
    // preempt the RX-complete handler (prio 4) of the same transfer; if the
    // next task were started now, that resumed handler would complete it as
    // a bogus success. With active_ false the stale on_complete() is ignored,
    // and the queue is restarted by the next transfer_async()/transfer() kick.
}
