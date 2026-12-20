#pragma once
// Видеокарта с загруженным модулем ядер: контекст, запуск ядра, массивы в памяти карты.

#include "CudaDriver.h"

#include <algorithm>
#include <string>
#include <type_traits>
#include <vector>

namespace kp::gpu {

class Device {
public:
    // Первая карта машины и модуль из текста PTX; ошибка компиляции PTX драйвером — в исключении. driver — CudaDriver::host():
    // ядра исполняет процессор.
    explicit Device(const char* ptx, const CudaDriver& driver = CudaDriver::shared());
    ~Device();
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    std::string name() const;
    int multiprocessors() const;
    Function function(const char* name) const;
    // Ресурсы ядра на нить после перевода PTX драйвером: регистров и байт локальной памяти (она — в памяти карты).
    int registers(Function kernel) const;
    int localBytes(Function kernel) const;
    // Ядро на count нитей группами по threads; arguments — адреса аргументов, как ждёт cuLaunchKernel.
    void launch(Function kernel, int count, void** arguments, int threads = 128) const;
    void synchronize() const;
    const CudaDriver& driver() const { return m_cuda; }

private:
    const CudaDriver& m_cuda;
    DeviceHandle m_device = 0;
    Context m_context = nullptr;
    Module m_module = nullptr;
};

// Массив простых данных в памяти карты. Копирование — байт в байт, поэтому раскладка T на CPU и на карте
// обязана совпадать (проверка — ядро layout в gpu/kernels/Motion.cu).
template <class T> class DeviceArray {
    static_assert(std::is_trivially_copyable_v<T>, "на карту копируются только простые данные");

public:
    // Пустому массиву — одно место: cuMemAlloc нуля байт — отказ CUDA_ERROR_INVALID_VALUE (у процессора его нет).
    DeviceArray(const Device& device, size_t count) : m_cuda(device.driver()), m_count(count) {
        m_cuda.check(m_cuda.memAlloc(&m_address, std::max(bytes(), sizeof(T))), "cuMemAlloc");
    }
    ~DeviceArray() { m_cuda.memFree(m_address); }
    DeviceArray(const DeviceArray&) = delete;
    DeviceArray& operator=(const DeviceArray&) = delete;

    void upload(const std::vector<T>& from) { m_cuda.check(m_cuda.memcpyHtoD(m_address, from.data(), bytes()), "cuMemcpyHtoD"); }
    void download(std::vector<T>& to) const { to.resize(m_count), m_cuda.check(m_cuda.memcpyDtoH(to.data(), m_address, bytes()), "cuMemcpyDtoH"); }
    // Только первые count чисел: массивы на карте берутся с запасом, а нужна их начальная часть.
    void upload(const std::vector<T>& from, size_t count) { m_cuda.check(m_cuda.memcpyHtoD(m_address, from.data(), count * sizeof(T)), "cuMemcpyHtoD"); }
    void download(std::vector<T>& to, size_t count) const { to.resize(count), m_cuda.check(m_cuda.memcpyDtoH(to.data(), m_address, count * sizeof(T)), "cuMemcpyDtoH"); }
    // Часть массива: count чисел с места first — правка одной записи без пересылки всех.
    void upload(const T* from, size_t first, size_t count) { m_cuda.check(m_cuda.memcpyHtoD(m_address + first * sizeof(T), from, count * sizeof(T)), "cuMemcpyHtoD"); }
    // Одно число с места index — без пересылки массива.
    T at(size_t index) const {
        T value;
        m_cuda.check(m_cuda.memcpyDtoH(&value, m_address + index * sizeof(T), sizeof(T)), "cuMemcpyDtoH");
        return value;
    }
    // Больше мест (count не меньше прежнего) с теми же числами в начале; хвост — как у нового массива. Поле адреса то же, поэтому
    // аргументы ядер (argument) остаются годными.
    void grow(size_t count) {
        Address bigger = 0;
        m_cuda.check(m_cuda.memAlloc(&bigger, count * sizeof(T)), "cuMemAlloc");
        m_cuda.check(m_cuda.memcpyDtoD(bigger, m_address, bytes()), "cuMemcpyDtoD");
        m_cuda.memFree(m_address), m_address = bigger, m_count = count;
    }
    // Аргумент ядра: адрес поля, в котором лежит адрес массива.
    void* argument() { return &m_address; }
    // Адрес массива на карте указателем — для полей структуры-аргумента ядра (HullArrays, RigidArrays); на CPU по нему не
    // читать. As — тип элемента так, как его видит модуль ядер (у модуля float он другой, а адрес тот же).
    template <class As = T> As* pointer() const { return reinterpret_cast<As*>(m_address); }
    Address address() const { return m_address; }
    size_t bytes() const { return m_count * sizeof(T); }

private:
    const CudaDriver& m_cuda;
    Address m_address = 0;
    size_t m_count;
};

} // namespace kp::gpu
