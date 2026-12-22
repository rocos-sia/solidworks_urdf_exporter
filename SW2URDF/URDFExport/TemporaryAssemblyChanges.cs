using System;
using System.Collections.Generic;

namespace SW2URDF.URDFExport
{
    // Record each inverse operation before changing CAD state. Attempt every restoration,
    // even if one feature becomes unavailable after an assembly rebuild.
    internal sealed class TemporaryAssemblyChanges : IDisposable
    {
        private readonly Stack<Action> restore = new Stack<Action>();

        internal void OnRestore(Action action) => restore.Push(action);

        public void Dispose()
        {
            var failures = new List<Exception>();
            while (restore.Count > 0)
            {
                try { restore.Pop()(); }
                catch (Exception error) { failures.Add(error); }
            }
            if (failures.Count != 0)
                throw new AggregateException("Could not fully restore the assembly. Check mates and fixed components.", failures);
        }
    }
}
